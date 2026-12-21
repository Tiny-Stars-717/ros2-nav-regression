#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <map>
#include <random>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>
namespace amr {
using std::string;
struct Goal {
  double x, y, yaw, limit;
  bool valid() const {
    return std::isfinite(x) && std::isfinite(y) && std::abs(yaw) <= M_PI &&
           limit > 0 && std::isfinite(limit);
  }
  bool operator==(const Goal &b) const {
    return std::tie(x, y, yaw, limit) == std::tie(b.x, b.y, b.yaw, b.limit);
  }
};
struct Job {
  Goal goal;
  size_t sequence;
  string state = "QUEUED", reason = "", result = "", uuid = "";
  double start = -1, wall = 0, remaining = NAN, updated = 0;
  int goal_index = 1, retry_count = 0, max_retries = 0;
  string first_result = "", first_reason = "";
};
struct Queue {
  std::map<string, Job> jobs;
  std::deque<string> waiting;
  string active;
  bool paused = false, isolated = false;
  size_t capacity = 32;
  int default_max_retries = 0;
  string submit(string id, Goal g) {
    if (id.empty() || !g.valid())
      return "INVALID";
    if (jobs.count(id))
      return jobs.at(id).goal == g ? "DUPLICATE" : "ID_CONFLICT";
    if (waiting.size() >= capacity)
      return "QUEUE_FULL";
    Job job{g, jobs.size() + 1};
    job.max_retries = default_max_retries;
    jobs.emplace(id, std::move(job));
    waiting.push_back(id);
    return "OK";
  }
  string dispatch(bool healthy, double wall) {
    if (!healthy || paused || isolated || !active.empty() || waiting.empty())
      return "";
    active = waiting.front();
    waiting.pop_front();
    auto &j = jobs.at(active);
    j.state = "SENDING";
    j.wall = wall;
    return active;
  }
  bool can_retry(const string &id, const string &result,
                 const string &why = "") const {
    if (id != active || !jobs.count(id))
      return false;
    const auto &j = jobs.at(id);
    if (j.state != "ACTIVE" || j.max_retries <= 0 ||
        j.retry_count >= j.max_retries)
      return false;
    if (result != "ABORTED")
      return false;
    if (!j.reason.empty())
      return false;
    if (!why.empty() && why != "ABORTED")
      return false;
    return true;
  }
  bool begin_retry(const string &id, const string &first_res,
                   const string &first_why, double wall) {
    if (!can_retry(id, first_res, first_why))
      return false;
    auto &j = jobs.at(id);
    if (j.first_result.empty()) {
      j.first_result = first_res;
      j.first_reason = first_why;
    }
    j.retry_count++;
    j.goal_index++;
    j.state = "SENDING";
    j.wall = wall;
    j.uuid.clear();
    return true;
  }
  bool finish(const string &id, string result, string why = "") {
    auto &j = jobs.at(id);
    if (j.state == "FINISHED")
      return false;
    if (j.reason.empty())
      j.reason = why;
    j.result = result;
    j.state = "FINISHED";
    if (id == active) {
      paused = !j.reason.empty() && j.reason != "OPERATOR";
      active.clear();
    } else
      waiting.erase(std::remove(waiting.begin(), waiting.end(), id),
                    waiting.end());
    return true;
  }
  bool cancel(const string &id, string why, double wall) {
    auto &j = jobs.at(id);
    if (j.state == "CANCELING" || j.state == "FINISHED")
      return false;
    if (j.state == "QUEUED" || j.state == "WAIT_READY")
      return finish(id, "CANCELED", why);
    j.wall = wall;
    j.state = "CANCELING";
    j.reason = why;
    return true;
  }
};
inline string deadline(const Job &j, double sim, double wall) {
  if (j.state == "SENDING" && wall - j.wall >= 5)
    return "NO_RESPONSE";
  if (j.state == "ACTIVE" && sim - j.start >= j.goal.limit)
    return "TIMEOUT";
  if (j.state == "CANCELING" && wall - j.wall >= 5)
    return "ISOLATE";
  return "";
}
struct Stream {
  double last = -1, period;
  int streak = 0;
  double hz = 0;
  double limit() const { return std::max(0.5, 5 * period); }
  void seen(double t) {
    if (t <= last)
      return;
    if (last >= 0)
      hz = 1 / (t - last);
    streak = t - last > limit() ? 1 : std::min(3, streak + 1);
    last = t;
  }
  bool ready(double t) const { return streak == 3 && t - last <= limit(); }
};
struct BlackoutWindow {
  double begin, end;
  BlackoutWindow(double from = 3., double until = 4.)
      : begin(from), end(until) {
    if (!std::isfinite(begin) || !std::isfinite(end) || begin < 0 ||
        end <= begin)
      throw std::invalid_argument(
          "Expected finite 0 <= blackout_start_s < blackout_end_s");
  }
};
inline bool blackout(double t, double start, bool enabled,
                     const BlackoutWindow &window = {}) {
  return enabled && start >= 0 && t >= start + window.begin &&
         t < start + window.end;
}
// Count only unplanned silence, including when the first post-gap frame
// has not arrived yet. A long scheduled gap must not trip the watchdog.
inline double scan_silence(double t, double last, double start, bool enabled,
                           const BlackoutWindow &window) {
  if (!enabled || start < 0)
    return t - last;
  const double overlap = std::max(0., std::min(t, start + window.end) -
                                          std::max(last, start + window.begin));
  return t - last - overlap;
}
struct FaultConfig {
  string mode =
      "passthrough"; // passthrough, blackout, random_drop, delay, noise
  double drop_prob = 0.0;
  uint64_t seed = 42;
  double delay_ms = 0.0;
  size_t queue_capacity = 32;
  double noise_sigma = 0.0;
  BlackoutWindow window;
};
struct FaultStats {
  size_t received = 0;
  size_t forwarded = 0;
  size_t dropped_active = 0;
  size_t dropped_overflow = 0;
  size_t delayed_queued = 0;
};
enum class FaultAction { FORWARD, DROP_ACTIVE, DROP_OVERFLOW, QUEUE_DELAY };
template <typename Payload> struct DelayEntry {
  double release_time = 0.0;
  size_t seq = 0;
  Payload payload;
};
class ScanFaultModel {
  FaultConfig cfg_;
  std::mt19937_64 rng_;
  std::uniform_real_distribution<double> uniform_{0.0, 1.0};
  std::normal_distribution<double> normal_{0.0, 1.0};

public:
  FaultStats stats;
  explicit ScanFaultModel(FaultConfig cfg = {})
      : cfg_(std::move(cfg)), rng_(cfg_.seed) {}
  void reset(uint64_t seed) {
    cfg_.seed = seed;
    rng_.seed(seed);
    uniform_.reset();
    normal_.reset();
    stats = {};
  }
  void reset() { reset(cfg_.seed); }
  const FaultConfig &config() const { return cfg_; }
  void apply_noise(std::vector<float> &ranges, float range_min,
                   float range_max) {
    if (cfg_.mode != "noise" || cfg_.noise_sigma <= 0.0)
      return;
    for (float &r : ranges) {
      if (std::isfinite(r) && r >= range_min && r <= range_max) {
        double noisy =
            static_cast<double>(r) + normal_(rng_) * cfg_.noise_sigma;
        noisy = std::max(static_cast<double>(range_min),
                         std::min(static_cast<double>(range_max), noisy));
        r = static_cast<float>(noisy);
      }
    }
  }
  FaultAction decide(double t, double task_start, size_t pending_delay_count) {
    stats.received++;
    if (cfg_.mode == "blackout") {
      if (blackout(t, task_start, true, cfg_.window)) {
        stats.dropped_active++;
        return FaultAction::DROP_ACTIVE;
      }
      stats.forwarded++;
      return FaultAction::FORWARD;
    }
    if (cfg_.mode == "random_drop") {
      if (uniform_(rng_) < cfg_.drop_prob) {
        stats.dropped_active++;
        return FaultAction::DROP_ACTIVE;
      }
      stats.forwarded++;
      return FaultAction::FORWARD;
    }
    if (cfg_.mode == "delay") {
      if (pending_delay_count >= cfg_.queue_capacity) {
        stats.dropped_overflow++;
        return FaultAction::DROP_OVERFLOW;
      }
      stats.delayed_queued++;
      return FaultAction::QUEUE_DELAY;
    }
    stats.forwarded++;
    return FaultAction::FORWARD;
  }
  double release_time(double now_s) const {
    return now_s + cfg_.delay_ms * 1e-3;
  }
  void mark_delayed_released() { stats.forwarded++; }
};
template <typename Payload> class DelayBuffer {
  std::deque<DelayEntry<Payload>> queue_;
  size_t capacity_;

public:
  explicit DelayBuffer(size_t capacity = 32) : capacity_(capacity) {}
  void clear() { queue_.clear(); }
  size_t size() const { return queue_.size(); }
  bool full() const { return queue_.size() >= capacity_; }
  bool push(double release_time, size_t seq, Payload p) {
    if (full())
      return false;
    queue_.push_back(DelayEntry<Payload>{release_time, seq, std::move(p)});
    return true;
  }
  std::vector<DelayEntry<Payload>> pop_ready(double now_s) {
    std::vector<DelayEntry<Payload>> ready;
    while (!queue_.empty() && queue_.front().release_time <= now_s) {
      ready.push_back(std::move(queue_.front()));
      queue_.pop_front();
    }
    return ready;
  }
};
inline double angle(double a) { return std::abs(std::remainder(a, 2 * M_PI)); }
struct Trace {
  double last = -1, x = 0, y = 0, length = 0;
  void sample(double t, double a, double b) {
    if (t <= last)
      return;
    if (last >= 0)
      length += std::hypot(a - x, b - y);
    last = t;
    x = a;
    y = b;
  }
};
} // namespace amr
