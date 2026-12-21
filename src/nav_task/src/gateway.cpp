#include "startup_parameters.hpp"
#include <chrono>
#include <fstream>
#include <iomanip>
#include <mutex>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <ros_gz_interfaces/msg/contacts.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sstream>
#include <std_msgs/msg/string.hpp>
#include <vector>

using namespace amr;
using Laser = sensor_msgs::msg::LaserScan;
using Odom = nav_msgs::msg::Odometry;
using Text = std_msgs::msg::String;
using Contacts = ros_gz_interfaces::msg::Contacts;
using namespace std::chrono_literals;

static inline int64_t steady_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

struct PerfIngress {
  size_t seq;
  int32_t sec;
  uint32_t nsec;
  int64_t ingress_ns;
  bool forwarded;
};

struct PerfRx {
  int32_t sec;
  uint32_t nsec;
  int64_t rx_ns;
};

struct PerfWriter {
  bool enabled = false;
  string dir;
  std::mutex ingress_mu;
  std::mutex rx_mu;
  std::vector<PerfIngress> ingress;
  std::vector<PerfRx> rx;

  ~PerfWriter() {
    if (!enabled)
      return;
    {
      std::ofstream out(dir + "perf_ingress.csv");
      out << "seq,stamp_sec,stamp_nsec,ingress_ns,forwarded\n";
      for (const auto &r : ingress) {
        out << r.seq << ',' << r.sec << ',' << r.nsec << ',' << r.ingress_ns
            << ',' << (r.forwarded ? 1 : 0) << '\n';
      }
    }
    {
      std::ofstream out(dir + "perf_rx.csv");
      out << "stamp_sec,stamp_nsec,rx_ns\n";
      for (const auto &r : rx) {
        out << r.sec << ',' << r.nsec << ',' << r.rx_ns << '\n';
      }
    }
  }
};

int main(int argc, char **argv) try {
  rclcpp::init(argc, argv);

  auto n = std::make_shared<rclcpp::Node>("scan_fault");
  auto dir = n->declare_parameter<string>("dir", ".") + "/";
  bool fault = n->declare_parameter<bool>("fault", false);
  string fault_mode = n->declare_parameter<string>(
      "fault_mode", fault ? "blackout" : "passthrough");
  if (fault && fault_mode == "passthrough")
    fault_mode = "blackout";
  double drop_prob = n->declare_parameter<double>("drop_prob", 0.0);
  int64_t fault_seed = n->declare_parameter<int64_t>("fault_seed", 42);
  double delay_ms = n->declare_parameter<double>("delay_ms", 0.0);
  int queue_cap = n->declare_parameter<int>("queue_capacity", 32);
  double noise_sigma = n->declare_parameter<double>("noise_sigma", 0.0);
  bool perf_mode = n->declare_parameter<bool>("perf_mode", false);
  string executor_mode = n->declare_parameter<string>("executor", "single");

  if (!std::isfinite(drop_prob) || drop_prob < 0 || drop_prob > 1 ||
      queue_cap < 1 || !std::isfinite(delay_ms) || delay_ms < 0 ||
      !std::isfinite(noise_sigma) || noise_sigma < 0 ||
      (fault_mode != "passthrough" && fault_mode != "blackout" &&
       fault_mode != "delay" && fault_mode != "noise" &&
       fault_mode != "random_drop"))
    throw std::invalid_argument("Invalid scan fault parameters");
  FaultConfig fcfg;
  fcfg.window = declare_window(*n);
  fcfg.mode = fault_mode;
  fcfg.drop_prob = drop_prob;
  fcfg.seed = static_cast<uint64_t>(fault_seed);
  fcfg.delay_ms = delay_ms;
  fcfg.queue_capacity = queue_cap > 0 ? static_cast<size_t>(queue_cap) : 32;
  fcfg.noise_sigma = noise_sigma;
  ScanFaultModel model(fcfg);
  DelayBuffer<Laser> delay_buf(fcfg.queue_capacity);

  PerfWriter perf;
  perf.enabled = perf_mode;
  perf.dir = dir;
  if (perf_mode) {
    perf.ingress.reserve(10000);
    perf.rx.reserve(10000);
  }

  std::ofstream scans;
  if (!perf_mode) {
    scans.open(dir + "scans.csv");
    scans << "stamp,forward,sequence,drop_reason\n"
          << std::fixed << std::setprecision(9);
  }

  std::mutex fault_mu;
  double start = -1;
  string active_key;
  size_t seq = 0;

  auto fault_group =
      n->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  rclcpp::SubscriptionOptions fault_sub_opts;
  fault_sub_opts.callback_group = fault_group;

  auto scan_qos = perf_mode ? rclcpp::QoS(100) : rclcpp::QoS(10);
  auto raw_qos = perf_mode ? rclcpp::QoS(100) : rclcpp::SensorDataQoS();
  auto out = n->create_publisher<Laser>("/scan", scan_qos);

  auto events = n->create_subscription<Text>(
      "/tasks/events", 50,
      [&](Text::ConstSharedPtr m) {
        std::istringstream s(m->data);
        string session, id, state;
        double t;
        if (s >> session >> id >> state >> t) {
          std::lock_guard<std::mutex> lk(fault_mu);
          if (state == "ACTIVE") {
            start = t;
            active_key = session + " " + id;
          }
          if (state == "FINISHED" && t >= start &&
              active_key == session + " " + id)
            start = -1;
        }
      },
      fault_sub_opts);

  auto raw = n->create_subscription<Laser>(
      "/scan_raw", raw_qos,
      [&](Laser::ConstSharedPtr m) {
        int64_t t_in = perf_mode ? steady_ns() : 0;
        double t = rclcpp::Time(m->header.stamp).seconds();
        size_t my_seq = 0;
        bool send = false;
        const char *reason = "ok";
        Laser copy;
        {
          std::lock_guard<std::mutex> lk(fault_mu);
          my_seq = ++seq;
          auto action = model.decide(t, start, delay_buf.size());
          if (action == FaultAction::DROP_ACTIVE) {
            send = false;
            reason = "active";
          } else if (action == FaultAction::DROP_OVERFLOW) {
            send = false;
            reason = "overflow";
          } else if (action == FaultAction::QUEUE_DELAY) {
            double release_at = model.release_time(n->now().seconds());
            copy = *m;
            if (!delay_buf.push(release_at, my_seq, std::move(copy))) {
              model.stats.dropped_overflow++;
              reason = "overflow";
            } else {
              reason = "delayed";
            }
            send = false;
          } else {
            send = true;
            if (fcfg.mode == "noise") {
              copy = *m;
              model.apply_noise(copy.ranges, copy.range_min, copy.range_max);
            }
          }
        }
        if (send) {
          if (fcfg.mode == "noise")
            out->publish(copy);
          else
            out->publish(*m);
        }
        if (perf_mode) {
          std::lock_guard<std::mutex> lk(perf.ingress_mu);
          perf.ingress.push_back({my_seq, m->header.stamp.sec,
                                  m->header.stamp.nanosec, t_in, send});
        } else {
          scans << t << ',' << (send ? 1 : 0) << ',' << my_seq << ',' << reason
                << std::endl;
        }
      },
      fault_sub_opts);

  rclcpp::TimerBase::SharedPtr delay_timer;
  if (fcfg.mode == "delay") {
    delay_timer = n->create_wall_timer(
        5ms,
        [&]() {
          std::vector<DelayEntry<Laser>> ready;
          {
            std::lock_guard<std::mutex> lk(fault_mu);
            ready = delay_buf.pop_ready(n->now().seconds());
            for (size_t i = 0; i < ready.size(); ++i)
              model.mark_delayed_released();
          }
          for (auto &entry : ready) {
            out->publish(entry.payload);
            if (!perf_mode) {
              double ts = rclcpp::Time(entry.payload.header.stamp).seconds();
              scans << ts << ",1," << entry.seq << ",released" << std::endl;
            }
          }
        },
        fault_group);
  }

  auto e = std::make_shared<rclcpp::Node>("nav_metrics");
  e->declare_parameter<bool>("perf_mode", perf_mode);
  auto metrics_group =
      e->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  rclcpp::SubscriptionOptions metrics_sub_opts;
  metrics_sub_opts.callback_group = metrics_group;

  auto stop = e->create_publisher<Text>("/evaluation/stop", 10);
  std::ofstream trace, contact, metrics;
  if (!perf_mode) {
    trace.open(dir + "trace.csv");
    contact.open(dir + "contact.csv");
    metrics.open(dir + "online.csv");
    trace << "stamp,x,y,yaw\n" << std::fixed << std::setprecision(9);
    contact << "stamp,a,b,valid\n";
    metrics << "time,path,error,yaw_error\n";
    contact.flush();
  }

  std::mutex metrics_mu;
  string key;
  Goal g{};
  Trace path;
  double next = -1;

  auto task = e->create_subscription<Text>(
      "/tasks/events", 50,
      [&](Text::ConstSharedPtr m) {
        std::istringstream s(m->data);
        string session, id, state;
        double t;
        Goal parsed{};
        if (s >> session >> id >> state >> t >> parsed.x >> parsed.y >>
            parsed.yaw) {
          std::lock_guard<std::mutex> lk(metrics_mu);
          if (state == "ACTIVE") {
            g = parsed;
            key = session + " " + id;
            path = {};
            next = t;
          }
          if (state == "FINISHED" && session + " " + id == key)
            key.clear();
        }
      },
      metrics_sub_opts);

  size_t truth_count = 0;
  auto truth = e->create_subscription<Odom>(
      "/truth", 100,
      [&](Odom::ConstSharedPtr m) {
        auto &p = m->pose.pose;
        double t = rclcpp::Time(m->header.stamp).seconds(), x = p.position.x,
               y = p.position.y;
        double yaw = 2 * atan2(p.orientation.z, p.orientation.w);
        std::lock_guard<std::mutex> lk(metrics_mu);
        if (perf_mode) {
          path.sample(t, x, y);
          ++truth_count;
          return;
        }
        trace << t << ',' << x << ',' << y << ',' << yaw << std::endl;
        if (!key.empty() && t >= next) {
          path.sample(t, x, y);
          next += .1;
          metrics << t << ',' << path.length << ',' << hypot(g.x - x, g.y - y)
                  << ',' << angle(yaw - g.yaw) << std::endl;
        }
      },
      metrics_sub_opts);

  auto hits = e->create_subscription<Contacts>(
      "/bumper", 100,
      [&](Contacts::ConstSharedPtr m) {
        if (perf_mode)
          return;
        std::lock_guard<std::mutex> lk(metrics_mu);
        for (auto &c : m->contacts) {
          auto a = c.collision1.name, b = c.collision2.name;
          bool valid = (a + b).find("barrier") != string::npos;
          double t = rclcpp::Time(m->header.stamp).seconds();
          contact << t << ',' << a << ',' << b << ',' << valid << std::endl;
          if (valid && !key.empty()) {
            Text msg;
            msg.data = key + " " + std::to_string(t) + " COLLISION";
            stop->publish(msg);
          }
        }
      },
      metrics_sub_opts);

  rclcpp::Subscription<Laser>::SharedPtr perf_probe;
  if (perf_mode) {
    perf_probe = e->create_subscription<Laser>(
        "/scan", scan_qos,
        [&](Laser::ConstSharedPtr m) {
          int64_t t_rx = steady_ns();
          std::lock_guard<std::mutex> lk(perf.rx_mu);
          perf.rx.push_back(
              {m->header.stamp.sec, m->header.stamp.nanosec, t_rx});
        },
        metrics_sub_opts);
  }

  if (executor_mode == "multi2") {
    rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 2);
    exec.add_node(n);
    exec.add_node(e);
    exec.spin();
  } else {
    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(n);
    exec.add_node(e);
    exec.spin();
  }
  if (perf_mode)
    std::ofstream(dir + "truth_check.csv")
        << "frames,path_m\n"
        << truth_count << "," << std::setprecision(12) << path.length << "\n";
  rclcpp::shutdown();
} catch (const std::invalid_argument &error) {
  RCLCPP_ERROR(rclcpp::get_logger("gateway"), "%s", error.what());
  rclcpp::shutdown();
  return 2;
}
