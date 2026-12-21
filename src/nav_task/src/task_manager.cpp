#include "startup_parameters.hpp"
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <fstream>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <iomanip>
#include <mutex>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <nav_interfaces/srv/task.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nlohmann/json.hpp>
#include <random>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <regex>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/string.hpp>
using namespace amr;
using Task = nav_interfaces::srv::Task;
using Nav = nav2_msgs::action::NavigateToPose;
using Handle = rclcpp_action::ClientGoalHandle<Nav>;
using Text = std_msgs::msg::String;
using Laser = sensor_msgs::msg::LaserScan;
using Odom = nav_msgs::msg::Odometry;
using Diag = diagnostic_msgs::msg::DiagnosticArray;
using namespace std::chrono_literals;
double wall() {
  return std::chrono::duration<double>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}
class Manager : public rclcpp::Node {
  Queue q;
  std::ofstream log, health;
  string session = std::to_string(std::random_device{}()) + "-" +
                   std::to_string(std::random_device{}());
  string map_id;
  BlackoutWindow window;
  bool fault, ready = false, localized = false;
  int max_retries = 0;
  std::mutex sensor_mu_;
  double last_tick = wall(), last_sim = -1, report = 0, boot = wall();
  Stream raw{-1, .2}, scan{-1, .2}, odom{-1, 1. / 30};
  size_t event_no = 0;
  rclcpp::CallbackGroup::SharedPtr ctrl_group_;
  rclcpp::CallbackGroup::SharedPtr sensor_group_;
  rclcpp_action::Client<Nav>::SharedPtr client;
  Handle::SharedPtr handle;
  rclcpp::Publisher<Text>::SharedPtr events;
  rclcpp::Publisher<Diag>::SharedPtr diag;
  std::vector<rclcpp::Service<Task>::SharedPtr> services;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs;
  rclcpp::TimerBase::SharedPtr timer;
  double sim() { return now().seconds(); }
  std::map<string, string> last_state;
  void event(string id) {
    auto &j = q.jobs.at(id);
    j.updated = sim();
    Text msg;
    std::ostringstream s;
    s << std::setprecision(14) << session << " " << id << " " << j.state << " "
      << j.updated << " " << j.goal.x << " " << j.goal.y << " " << j.goal.yaw
      << " " << j.reason;
    s << " steady=" << wall() << " previous=" << last_state[id];
    msg.data = s.str();
    msg.data += " seq=" + std::to_string(event_no + 1);
    events->publish(msg);
    log << std::setprecision(14) << "{\"seq\":" << ++event_no
        << ",\"node\":\"task_manager\",\"previous\":\"" << last_state[id]
        << "\""
        << ",\"session\":\"" << session << "\",\"id\":\"" << id
        << "\",\"state\":\"" << j.state << "\",\"sim\":" << j.updated
        << ",\"steady\":" << wall() << ",\"uuid\":\"" << j.uuid
        << "\",\"goal_index\":" << j.goal_index << ",\"first_result\":\""
        << j.first_result << "\",\"result\":\"" << j.result
        << "\",\"reason\":\"" << j.reason << "\"}" << std::endl;
    last_state[id] = j.state;
  }
  void done(string id, string result, string why) {
    if (q.finish(id, result, why)) {
      handle.reset();
      event(id);
    }
  }
  void request_cancel(Handle::SharedPtr h) {
    const auto uuid = h->get_goal_id();
    try {
      client->async_cancel_goal(h, [this, uuid](auto response) {
        bool accepted =
            response->return_code == 0 &&
            std::any_of(response->goals_canceling.begin(),
                        response->goals_canceling.end(), [&](const auto &goal) {
                          return goal.goal_id.uuid == uuid;
                        });
        RCLCPP_INFO(get_logger(),
                    "Cancel response for %s: %s, awaiting terminal result",
                    rclcpp_action::to_string(uuid).c_str(),
                    accepted ? "accepted" : "not accepted");
      });
    } catch (const rclcpp_action::exceptions::UnknownGoalHandleError &e) {
      RCLCPP_WARN(get_logger(), "Cancel raced with result: %s", e.what());
    }
  }
  void cancel(string id, string why) {
    if (q.cancel(id, why, wall())) {
      event(id);
      if (id == q.active && handle)
        request_cancel(handle);
    }
  }
  void send(string id) {
    auto &g = q.jobs.at(id).goal;
    Nav::Goal goal;
    goal.pose.header.frame_id = "map";
    goal.pose.header.stamp = now();
    goal.pose.pose.position.x = g.x;
    goal.pose.pose.position.y = g.y;
    goal.pose.pose.orientation.w = cos(.5 * g.yaw);
    goal.pose.pose.orientation.z = sin(.5 * g.yaw);
    rclcpp_action::Client<Nav>::SendGoalOptions opts;
    opts.goal_response_callback = [this, id](Handle::SharedPtr h) {
      if (id != q.active) {
        if (h)
          request_cancel(h);
        return;
      }
      if (!h) {
        done(id, "REJECTED", "REJECTED");
        return;
      }
      auto &j = q.jobs.at(id);
      j.uuid = rclcpp_action::to_string(h->get_goal_id());
      handle = h;
      if (j.state == "CANCELING") {
        request_cancel(h);
        return;
      }
      if (wall() - j.wall >= 5) {
        cancel(id, "NO_RESPONSE");
        return;
      }
      j.state = "ACTIVE";
      j.start = sim();
      event(id);
    };
    opts.feedback_callback = [this,
                              id](Handle::SharedPtr h,
                                  std::shared_ptr<const Nav::Feedback> f) {
      if (id == q.active && h == handle) {
        auto &j = q.jobs.at(id);
        j.remaining = f->distance_remaining;
        j.updated = sim();
      }
    };
    opts.result_callback = [this, id](const Handle::WrappedResult &r) {
      if (id != q.active || !handle || handle->get_goal_id() != r.goal_id)
        return;
      auto &job = q.jobs.at(id);
      if (job.state == "ACTIVE" && sim() - job.start >= job.goal.limit)
        job.reason = "TIMEOUT";
      using Code = rclcpp_action::ResultCode;
      if (r.code == Code::SUCCEEDED)
        done(id, "SUCCEEDED", "");
      else if (r.code == Code::CANCELED)
        done(id, "CANCELED", "EXTERNAL_CANCEL");
      else if (q.can_retry(id, "ABORTED", "ABORTED")) {
        auto &j = q.jobs.at(id);

        j.state = "RETRYING";
        j.result = "ABORTED";
        j.reason = "ABORTED";
        event(id);
        j.result.clear();
        j.reason.clear();
        j.state = "ACTIVE";
        q.begin_retry(id, "ABORTED", "ABORTED", wall());
        handle.reset();
        send(id);
      } else
        done(id, "ABORTED", "ABORTED");
    };
    event(id);
    client->async_send_goal(goal, opts);
  }
  void api(string method, Task::Request &a, Task::Response &b) {
    b.session_id = session;
    b.code = "OK";
    b.remaining = NAN;
    b.ahead = -1;
    if (method == "query" && a.task_id.empty()) {
      b.state = q.isolated ? "ISOLATED"
                : q.paused ? "PAUSED"
                : ready    ? "READY"
                           : "WAIT_READY";
      b.ahead = q.waiting.size();
      return;
    }
    if (a.session_id != session) {
      b.code = "STALE_SESSION";
      return;
    }
    string id = a.task_id;
    if (method == "resume") {
      if (!ready || q.isolated || !q.active.empty()) {
        b.code = "BLOCKED";
        return;
      }
      q.paused = false;
      b.state = "READY";
      return;
    }
    if (method == "submit") {
      if (q.isolated) {
        b.code = "BLOCKED";
        return;
      }
      static const std::regex valid("[A-Za-z0-9_.-]{1,80}");
      if (!std::regex_match(id, valid) || a.map_id != map_id ||
          a.frame_id != "map") {
        b.code = "INVALID";
        return;
      }
      b.code = q.submit(id, {a.x, a.y, a.yaw, a.timeout_s});
      if (b.code == "OK")
        event(id);
      else if (b.code != "DUPLICATE")
        return;
    }
    if (!q.jobs.count(id)) {
      b.code = "NOT_FOUND";
      return;
    }
    if (method == "cancel")
      cancel(id, "OPERATOR");
    auto &j = q.jobs.at(id);
    b.state = j.state;
    b.reason = j.reason;
    b.result = j.result;
    b.sequence = j.sequence;
    b.remaining = j.remaining;
    b.updated = j.updated;
    b.ahead =
        (j.state == "QUEUED" || j.state == "WAIT_READY")
            ? std::distance(q.waiting.begin(),
                            std::find(q.waiting.begin(), q.waiting.end(), id)) +
                  !q.active.empty()
            : 0;
  }
  void tick() {
    double t = sim(), w = wall();
    if (t > last_sim) {
      last_sim = t;
      last_tick = w;
    }
    string id = q.active;
    double start = id.empty() ? -1 : q.jobs.at(id).start;
    bool expected = blackout(t, start, fault, window);
    bool online = client->action_server_is_ready();
    bool stalled = w - last_tick >= 15;
    bool loc_snap = false, raw_ok = false, odom_ok = false, scan_ok = false;
    double raw_hz = 0, scan_hz = 0, odom_hz = 0;
    double raw_last = -1, scan_last = -1, odom_last = -1;
    double raw_lim = 0, scan_lim = 0, odom_lim = 0;
    {
      std::lock_guard<std::mutex> lk(sensor_mu_);
      loc_snap = localized;
      raw_ok = raw.ready(t);
      odom_ok = odom.ready(t);
      scan_ok = scan.ready(t);
      raw_hz = raw.hz;
      scan_hz = scan.hz;
      odom_hz = odom.hz;
      raw_last = raw.last;
      scan_last = scan.last;
      odom_last = odom.last;
      raw_lim = raw.limit();
      scan_lim = scan.limit();
      odom_lim = odom.limit();
    }
    ready = online && loc_snap && !stalled && raw_ok && odom_ok && scan_ok &&
            !expected;
    if (w - report > .5) {
      health << std::setprecision(12) << w << ',' << t << ',' << raw_last << ','
             << scan_last << ',' << odom_last << ',' << raw_hz << ',' << scan_hz
             << ',' << odom_hz << ',' << expected << ',' << scan_ok << ','
             << ready << ',' << (id.empty() ? NAN : q.jobs.at(id).remaining)
             << std::endl;
      Diag d;
      d.header.stamp = now();
      diagnostic_msgs::msg::DiagnosticStatus s;
      s.name = "amr";
      s.hardware_id = "simulation";
      s.level = q.isolated ? 2 : ready ? 0 : 1;
      s.message = q.isolated  ? "ISOLATED"
                  : stalled   ? "CLOCK_STOP"
                  : !online   ? "NAV_OFFLINE"
                  : !loc_snap ? "NOT_LOCALIZED"
                  : !raw_ok   ? "RAW_LOST"
                  : !odom_ok  ? "ODOM_LOST"
                  : expected  ? "INJECTION"
                  : !scan_ok  ? "SCAN_LOST"
                              : "OK";
      auto add = [&](string key, double value) {
        diagnostic_msgs::msg::KeyValue v;
        v.key = key;
        v.value = std::to_string(value);
        s.values.push_back(v);
      };
      add("raw_stamp", raw_last);
      add("scan_stamp", scan_last);
      add("odom_stamp", odom_last);
      add("clock_age_wall", w - last_tick);
      add("queue", q.waiting.size());
      add("raw_hz", raw_hz);
      add("scan_hz", scan_hz);
      add("odom_hz", odom_hz);
      add("scan_age", t - scan_last);
      add("raw_age", t - raw_last);
      add("odom_age", t - odom_last);
      d.status.push_back(s);
      diag->publish(d);
      report = w;
    }
    if (id.empty()) {
      if (q.isolated)
        return;
      if (q.waiting.empty())
        boot = w;
      if (!q.waiting.empty() && !ready && w - boot > 120 && !q.paused) {
        q.paused = true;
        done(q.waiting.front(), "UNAVAILABLE",
             online ? "NOT_READY" : "NAV_OFFLINE");
        return;
      }
      if (!q.waiting.empty() && !q.paused) {
        auto &front = q.jobs.at(q.waiting.front());
        if (front.state == "QUEUED") {
          front.state = "WAIT_READY";
          event(q.waiting.front());
        }
      }
      id = q.dispatch(ready, w);
      if (!id.empty())
        send(id);
      return;
    }
    auto why = deadline(q.jobs.at(id), t, w);
    if (why == "ISOLATE") {
      q.isolated = true;
      done(id, "UNCONFIRMED", why);
    } else if (!why.empty())
      cancel(id, why);
    else if (stalled)
      cancel(id, "CLOCK_STOP");
    else if (!online)
      cancel(id, "NAV_OFFLINE");
    else if (t - raw_last > raw_lim + 1 || t - odom_last > odom_lim + 1 ||
             (!expected &&
              scan_silence(t, scan_last, start, fault, window) > scan_lim + 1))
      cancel(id, "SENSOR_LOST");
  }

public:
  Manager() : Node("task_manager") {
    map_id = declare_parameter<string>("map_id", "aisle", startup_only());
    if (map_id.find_first_not_of(" \t\n\r") == string::npos)
      throw std::invalid_argument("map_id cannot be empty");
    window = declare_window(*this);
    string dir = declare_parameter<string>("dir", ".");
    // A crash may leave goals owned by a different process. Fail closed
    // until the caller rebuilds Nav2 and starts a fresh episode directory.
    using Json = nlohmann::json;
    std::ifstream history(dir + "/events.jsonl");
    std::map<std::pair<string, string>, Json> previous;
    for (string line; std::getline(history, line);) {
      auto item = Json::parse(line);
      previous[{item.at("session").get<string>(),
                item.at("id").get<string>()}] = item;
      event_no = std::max(event_no, item.at("seq").get<size_t>());
    }
    health.open(dir + "/health.csv", std::ios::app);
    if (health.tellp() == 0)
      health << "steady,sim,raw_stamp,scan_stamp,odom_stamp,raw_hz,scan_hz,"
                "odom_hz,expected,scan_ok,ready,remaining\n";
    log.open(dir + "/events.jsonl", std::ios::app);
    log.exceptions(std::ios::badbit | std::ios::failbit);
    for (auto &[key, item] : previous) {
      if (item.value("state", "") != "FINISHED") {
        q.isolated = true;
        item["previous"] = item["state"];
        item["state"] = "FINISHED";
        item["reason"] = "INTERRUPTED";
        item["result"] = "UNCONFIRMED";
        item["seq"] = ++event_no;
        item["steady"] = wall();
        item["sim"] = nullptr;
        log << item.dump() << std::endl;
      }
      if (item.value("result", "") == "UNCONFIRMED")
        q.isolated = true;
    }
    if (!log)
      throw std::runtime_error("event log unavailable");
    fault = declare_parameter<bool>("fault", false);
    max_retries = declare_parameter<int>("max_retries", 0);
    if (max_retries < 0 || max_retries > 1)
      throw std::invalid_argument("max_retries must be 0 or 1");
    q.default_max_retries = max_retries;
    declare_parameter<string>("executor", "single");
    int capacity = declare_parameter<int>("capacity", 32);
    if (capacity <= 0)
      throw std::invalid_argument("capacity");
    q.capacity = capacity;
    ctrl_group_ =
        create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    sensor_group_ =
        create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions sensor_opts;
    sensor_opts.callback_group = sensor_group_;
    client = rclcpp_action::create_client<Nav>(this, "navigate_to_pose",
                                               ctrl_group_);
    events = create_publisher<Text>("/tasks/events", 50);
    diag = create_publisher<Diag>("/diagnostics", 10);
    for (string method : {"submit", "query", "cancel", "resume"})
      services.push_back(create_service<Task>(
          "/tasks/" + method,
          [this, method](Task::Request::SharedPtr a,
                         Task::Response::SharedPtr b) { api(method, *a, *b); },
          rclcpp::ServicesQoS(), ctrl_group_));
    using Pose = geometry_msgs::msg::PoseWithCovarianceStamped;
    subs.push_back(create_subscription<Pose>(
        "/amcl_pose", rclcpp::QoS(1).transient_local(),
        [this](Pose::ConstSharedPtr m) {
          std::lock_guard<std::mutex> lk(sensor_mu_);
          localized = m->header.frame_id == "map" &&
                      m->pose.covariance[0] < .32 &&
                      m->pose.covariance[7] < .32;
        },
        sensor_opts));
    subs.push_back(create_subscription<Laser>(
        "/scan_raw", 10,
        [this](Laser::ConstSharedPtr m) {
          std::lock_guard<std::mutex> lk(sensor_mu_);
          raw.seen(rclcpp::Time(m->header.stamp).seconds());
        },
        sensor_opts));
    subs.push_back(create_subscription<Laser>(
        "/scan", 10,
        [this](Laser::ConstSharedPtr m) {
          std::lock_guard<std::mutex> lk(sensor_mu_);
          scan.seen(rclcpp::Time(m->header.stamp).seconds());
        },
        sensor_opts));
    subs.push_back(create_subscription<Odom>(
        "/odom", 10,
        [this](Odom::ConstSharedPtr m) {
          std::lock_guard<std::mutex> lk(sensor_mu_);
          odom.seen(rclcpp::Time(m->header.stamp).seconds());
        },
        sensor_opts));
    rclcpp::SubscriptionOptions ctrl_opts;
    ctrl_opts.callback_group = ctrl_group_;
    subs.push_back(create_subscription<Text>(
        "/evaluation/stop", 10,
        [this](Text::ConstSharedPtr m) {
          std::istringstream s(m->data);
          string sid, id, reason;
          double stamp;
          if (s >> sid >> id >> stamp >> reason && sid == session &&
              id == q.active && reason == "COLLISION")
            cancel(id, reason);
        },
        ctrl_opts));
    timer = create_wall_timer(50ms, [this]() { tick(); }, ctrl_group_);
  }
};
int main(int argc, char **argv) try {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<Manager>();
  auto mode = node->get_parameter("executor").as_string();
  if (mode == "multi2") {
    rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 2);
    exec.add_node(node);
    exec.spin();
  } else {
    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(node);
    exec.spin();
  }
  rclcpp::shutdown();
} catch (const std::invalid_argument &error) {
  RCLCPP_ERROR(rclcpp::get_logger("task_manager"), "%s", error.what());
  rclcpp::shutdown();
  return 2;
}
