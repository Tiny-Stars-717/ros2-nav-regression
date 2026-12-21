#include "core.hpp"
#include <gtest/gtest.h>
using namespace amr;
const Goal normal{1, 2, 0, 5};
TEST(Admission, IdempotencyBeforeCapacity) {
  Queue q;
  q.capacity = 1;
  EXPECT_EQ(q.submit("a", normal), "OK");
  EXPECT_EQ(q.submit("a", normal), "DUPLICATE");
  EXPECT_EQ(q.submit("a", {2, 2, 0, 5}), "ID_CONFLICT");
  EXPECT_EQ(q.submit("b", normal), "QUEUE_FULL");
  EXPECT_EQ(q.submit("b", {1, NAN, 0, 5}), "INVALID");
  EXPECT_EQ(q.submit("", normal), "INVALID");
  EXPECT_EQ(q.submit("b", {1, 1, M_PI + 0.1, 1}), "INVALID");
  EXPECT_EQ(q.submit("b", {1, 1, 1, -1}), "INVALID");
}
TEST(Dispatch, CancellationInterlock) {
  Queue q;
  for (auto id : {"A", "B", "C"})
    q.submit(id, normal);
  EXPECT_EQ(q.dispatch(false, 0), "");
  ASSERT_EQ(q.dispatch(true, 0), "A");
  EXPECT_TRUE(q.cancel("B", "OPERATOR", 1));
  EXPECT_TRUE(q.cancel("A", "OPERATOR", 2));
  EXPECT_FALSE(q.cancel("A", "TIMEOUT", 3));
  EXPECT_EQ(q.dispatch(true, 4), "");
  EXPECT_EQ(deadline(q.jobs.at("A"), 0, 7), "ISOLATE");
  EXPECT_TRUE(q.finish("A", "CANCELED"));
  EXPECT_EQ(q.dispatch(true, 9), "C");
  EXPECT_FALSE(q.finish("A", "SUCCEEDED"));
  EXPECT_EQ(q.active, "C");
}
TEST(Dispatch, TerminalRace) {
  Queue q;
  q.submit("a", normal);
  q.submit("b", normal);
  q.dispatch(true, 0);
  auto &job = q.jobs.at("a");
  EXPECT_EQ(deadline(job, 100, 5), "NO_RESPONSE");
  job.state = "ACTIVE";
  job.start = 20;
  EXPECT_EQ(deadline(job, 24.99, 200), "");
  EXPECT_EQ(deadline(job, 25, 201), "TIMEOUT");
  q.cancel("a", "TIMEOUT", 202);
  q.finish("a", "SUCCEEDED");
  EXPECT_EQ(job.reason, "TIMEOUT");
  EXPECT_TRUE(q.paused);
  EXPECT_EQ(q.dispatch(true, 203), "");
}
TEST(Health, DuplicateAndRecovery) {
  Stream s{-1, .2};
  for (double t : {.1, .3, .5})
    s.seen(t);
  EXPECT_TRUE(s.ready(.6));
  EXPECT_FALSE(s.ready(1.6));
  s.seen(1.7);
  s.seen(1.7);
  s.seen(1.9);
  EXPECT_FALSE(s.ready(1.9));
  s.seen(2.1);
  EXPECT_TRUE(s.ready(2.1));
}
TEST(Health, GapBoundaries) {
  EXPECT_TRUE(blackout(13, 10, true));
  EXPECT_FALSE(blackout(14, 10, true));
  EXPECT_FALSE(blackout(13, -1, true));
  EXPECT_FALSE(blackout(13, 10, false));
}
TEST(Metrics, PathAndAngle) {
  Trace t;
  t.sample(.1, 0, 0);
  t.sample(.2, 3, 0);
  t.sample(.2, 10, 10);
  t.sample(.3, 3, 4);
  EXPECT_DOUBLE_EQ(t.length, 7);
  EXPECT_NEAR(angle(2 * M_PI - .02), .02, 1e-9);
}
TEST(Fault, RandomDropDeterministic) {
  FaultConfig cfg;
  cfg.mode = "random_drop";
  cfg.drop_prob = 0.4;
  cfg.seed = 2026;
  ScanFaultModel a(cfg), b(cfg);
  std::vector<bool> seq_a, seq_b, seq_reset;
  for (int i = 0; i < 40; ++i) {
    seq_a.push_back(a.decide(i * 0.2, 0.0, 0) == FaultAction::DROP_ACTIVE);
    seq_b.push_back(b.decide(i * 0.2, 0.0, 0) == FaultAction::DROP_ACTIVE);
  }
  EXPECT_EQ(seq_a, seq_b);
  a.reset(2026);
  for (int i = 0; i < 40; ++i)
    seq_reset.push_back(a.decide(i * 0.2, 0.0, 0) == FaultAction::DROP_ACTIVE);
  EXPECT_EQ(seq_a, seq_reset);
  EXPECT_GT(a.stats.dropped_active, 0u);
  EXPECT_GT(a.stats.forwarded, 0u);
  EXPECT_EQ(a.stats.received, 40u);
}
TEST(Fault, DelayScheduleAndOverflow) {
  FaultConfig cfg;
  cfg.mode = "delay";
  cfg.delay_ms = 200.0;
  cfg.queue_capacity = 2;
  ScanFaultModel model(cfg);
  DelayBuffer<int> buf(cfg.queue_capacity);

  EXPECT_EQ(model.decide(0.0, 0.0, buf.size()), FaultAction::QUEUE_DELAY);
  EXPECT_TRUE(buf.push(model.release_time(1.0), 1, 101));
  EXPECT_EQ(model.decide(0.1, 0.0, buf.size()), FaultAction::QUEUE_DELAY);
  EXPECT_TRUE(buf.push(model.release_time(1.1), 2, 102));
  EXPECT_EQ(model.decide(0.15, 0.0, buf.size()), FaultAction::DROP_OVERFLOW);
  EXPECT_EQ(model.stats.dropped_overflow, 1u);

  EXPECT_TRUE(buf.pop_ready(1.19).empty());
  auto r1 = buf.pop_ready(1.20);
  ASSERT_EQ(r1.size(), 1u);
  EXPECT_EQ(r1[0].payload, 101);
  auto r2 = buf.pop_ready(1.30);
  ASSERT_EQ(r2.size(), 1u);
  EXPECT_EQ(r2[0].payload, 102);
  EXPECT_EQ(buf.size(), 0u);
}
TEST(Fault, RangeNoiseClipAndInvalidPassthrough) {
  FaultConfig cfg;
  cfg.mode = "noise";
  cfg.noise_sigma = 0.5;
  cfg.seed = 99;
  ScanFaultModel model(cfg);
  const float rmin = 0.1f, rmax = 3.5f;
  std::vector<float> ranges = {0.11f,    3.49f,     1.5f,  NAN,
                               INFINITY, -INFINITY, 0.01f, 9.9f};
  model.apply_noise(ranges, rmin, rmax);
  EXPECT_GE(ranges[0], rmin);
  EXPECT_LE(ranges[0], rmax);
  EXPECT_GE(ranges[1], rmin);
  EXPECT_LE(ranges[1], rmax);
  EXPECT_GE(ranges[2], rmin);
  EXPECT_LE(ranges[2], rmax);
  EXPECT_TRUE(std::isnan(ranges[3]));
  EXPECT_TRUE(std::isinf(ranges[4]) && ranges[4] > 0);
  EXPECT_TRUE(std::isinf(ranges[5]) && ranges[5] < 0);
  EXPECT_FLOAT_EQ(ranges[6], 0.01f);
  EXPECT_FLOAT_EQ(ranges[7], 9.9f);
}
TEST(Recovery, RetryOnceAndStopOnSecondAbort) {
  Queue q;
  q.default_max_retries = 1;
  EXPECT_EQ(q.submit("r1", normal), "OK");
  ASSERT_EQ(q.dispatch(true, 0.0), "r1");
  auto &j = q.jobs.at("r1");
  j.state = "ACTIVE";
  EXPECT_FALSE(q.can_retry("r1", "SUCCEEDED"));
  EXPECT_FALSE(q.can_retry("r1", "ABORTED", "COLLISION"));
  EXPECT_FALSE(q.can_retry("r1", "ABORTED", "TIMEOUT"));
  EXPECT_FALSE(q.can_retry("r1", "CANCELED", "OPERATOR"));
  EXPECT_TRUE(q.can_retry("r1", "ABORTED", "ABORTED"));
  EXPECT_TRUE(q.begin_retry("r1", "ABORTED", "ABORTED", 1.0));
  EXPECT_EQ(j.goal_index, 2);
  EXPECT_EQ(j.retry_count, 1);
  EXPECT_EQ(j.first_result, "ABORTED");
  EXPECT_EQ(j.state, "SENDING");
  j.state = "ACTIVE";
  EXPECT_FALSE(q.can_retry("r1", "ABORTED", "ABORTED"));
  EXPECT_TRUE(q.finish("r1", "ABORTED", "ABORTED"));
  EXPECT_TRUE(q.paused);

  Queue no_retry;
  no_retry.default_max_retries = 0;
  no_retry.submit("r0", normal);
  no_retry.dispatch(true, 0.0);
  no_retry.jobs.at("r0").state = "ACTIVE";
  EXPECT_FALSE(no_retry.can_retry("r0", "ABORTED", "ABORTED"));
}

TEST(Health, ConfiguredWindowMatchesGateway) {
  FaultConfig cfg;
  cfg.mode = "blackout";
  cfg.window = {0.5, 1.25};
  ScanFaultModel model(cfg);
  for (double t : {10., 10.5, 11., 11.25, 13.}) {
    const bool expected = t >= 10.5 && t < 11.25;
    EXPECT_EQ(blackout(t, 10., true, cfg.window), expected);
    EXPECT_EQ(model.decide(t, 10., 0) == FaultAction::DROP_ACTIVE, expected);
  }
  EXPECT_TRUE(blackout(10., 10., true, {0., 1.}));
}
TEST(Health, RejectInvalidWindow) {
  EXPECT_THROW(BlackoutWindow(-1, 1), std::invalid_argument);
  EXPECT_THROW(BlackoutWindow(3, 3), std::invalid_argument);
  EXPECT_THROW(BlackoutWindow(4, 3), std::invalid_argument);
  EXPECT_THROW(BlackoutWindow(NAN, 4), std::invalid_argument);
  EXPECT_THROW(BlackoutWindow(0, INFINITY), std::invalid_argument);
}

TEST(Health, LongScheduledGapDoesNotMaskUnexpectedOutage) {
  BlackoutWindow window{1, 5};
  EXPECT_NEAR(scan_silence(15.1, 10.9, 10, true, window), .2, 1e-9);
  EXPECT_GT(scan_silence(18, 10.9, 10, true, window), 2.);
  EXPECT_NEAR(scan_silence(15.1, 10.9, 10, false, window), 4.2, 1e-9);
}
