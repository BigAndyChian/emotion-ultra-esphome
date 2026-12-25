// Host-side unit tests for emotion_fall_core (no ESP dependencies).
//
// Build & run locally:
/*   g++ -std=c++17 -O1 -g -Wall -Wextra -Werror \
 *       -fsanitize=address,undefined -fno-omit-frame-pointer \
 *       -I components/emotion_sensors \
 *       tools/host_tests/emotion_fall_core_test.cpp \
 *       components/emotion_sensors/emotion_fall_core.cpp \
 *       -o /tmp/emotion_fall_core_test && /tmp/emotion_fall_core_test
 */
#include "emotion_fall_core.h"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <vector>

using namespace emotion_fall;

static int g_failures = 0;

#define CHECK(cond, msg)                                                        \
  do {                                                                          \
    if (!(cond)) {                                                              \
      std::printf("FAIL %s:%d: %s (%s)\n", __FILE__, __LINE__, msg, #cond);      \
      ++g_failures;                                                             \
    }                                                                           \
  } while (0)

// Build a vertical or horizontal "person" cluster.
static void add_upright(std::vector<Point> &pts, int32_t cluster, float x, float y,
                        float base_z, size_t n = 6)
{
  for (size_t i = 0; i < n; ++i) {
    Point p{};
    p.x = x + 0.15F * static_cast<float>(i % 2);
    p.y = y + 0.10F * static_cast<float>((i / 2) % 2);
    p.z = base_z + (0.95F * static_cast<float>(i) / static_cast<float>(n - 1));
    p.dop_idx = 0;
    p.cluster_id = cluster;
    pts.push_back(p);
  }
}

static void add_lying(std::vector<Point> &pts, int32_t cluster, float x, float y,
                      float base_z, size_t n = 6)
{
  for (size_t i = 0; i < n; ++i) {
    Point p{};
    p.x = x + 0.1F * static_cast<float>(i % 2);
    p.y = y - 0.7F + (1.5F * static_cast<float>(i) / static_cast<float>(n - 1));
    p.z = base_z + 0.02F * static_cast<float>(i % 3);
    p.dop_idx = 0;
    p.cluster_id = cluster;
    pts.push_back(p);
  }
}

static void add_noise(std::vector<Point> &pts, int32_t cluster, size_t n = 2)
{
  for (size_t i = 0; i < n; ++i) {
    Point p{};
    p.x = 0.3F * static_cast<float>(i);
    p.y = 3.0F;
    p.z = 1.0F;
    p.cluster_id = cluster;
    pts.push_back(p);
  }
}

static Result feed(Detector &d, const std::vector<Point> &pts, uint64_t t)
{
  return process_frame(d, pts.empty() ? nullptr : pts.data(), pts.size(), t);
}

static void test_clusters()
{
  Config cfg = default_config();
  std::vector<Point> pts;
  add_upright(pts, 7, 0.0F, 2.0F, 0.0F, 5);
  add_lying(pts, 3, 1.5F, 3.0F, 0.2F, 9);
  add_noise(pts, 9, 2);  // below min_points
  // invalid points: NaN and out of range
  Point nan_pt{};
  nan_pt.x = std::nanf("");
  nan_pt.cluster_id = 11;
  pts.push_back(nan_pt);
  Point far_pt{};
  far_pt.x = 99.0F;
  far_pt.cluster_id = 3;  // must be filtered before affecting cluster 3
  pts.push_back(far_pt);
  ClusterFeature out[kMaxClusters];
  size_t n = extract_clusters(pts.data(), pts.size(), cfg, out, kMaxClusters);
  CHECK(n == 2, "two valid clusters");
  CHECK(out[0].id == 3 && out[0].count == 9, "sorted by size, invalid filtered");
  CHECK(out[1].id == 7 && out[1].count == 5, "second cluster");
  CHECK(std::fabs(out[1].z_span - 0.95F) < 1e-4F, "upright z span");
  CHECK(std::fabs(out[0].z_span - 0.04F) < 1e-4F, "lying z span");
  CHECK(n == 2 && out[1].count == 5, "far point did not pollute cluster");
  CHECK(extract_clusters(nullptr, 5, cfg, out, kMaxClusters) == 0, "null points safe");
  CHECK(extract_clusters(pts.data(), pts.size(), cfg, out, 0) == 0, "zero max_out safe");
}

static void test_upright_to_fall_recover()
{
  Detector d;
  init(d);
  std::vector<Point> pts;
  uint64_t t = 1000;
  // 2.5 s upright
  for (int i = 0; i < 50; ++i) {
    pts.clear();
    add_upright(pts, 1, 0.0F, 2.5F, 0.5F);
    Result r = feed(d, pts, t);
    CHECK(!r.alarm, "no alarm while upright");
    CHECK(r.state == STATE_MONITORING, "monitoring while upright");
    t += 50;
  }
  // Fall: lying for 2.5 s
  bool saw_candidate = false;
  bool saw_event = false;
  uint64_t confirm_t = 0;
  for (int i = 0; i < 50; ++i) {
    pts.clear();
    add_lying(pts, 1, 0.0F, 2.5F, 0.2F);
    Result r = feed(d, pts, t);
    if (r.state == STATE_CANDIDATE) saw_candidate = true;
    if (r.fall_event) {
      saw_event = true;
      confirm_t = t;
    }
    t += 50;
  }
  CHECK(saw_candidate, "candidate phase seen");
  CHECK(saw_event, "fall event fired");
  CHECK(d.alarm, "alarm latched");
  // Confirm should happen at ~1.5s after drop (allow sparse frame jitter).
  CHECK(confirm_t > 0 && confirm_t < 1000 + 2500 + 1500 + 600, "confirm latency reasonable");

  // Keep lying 3 more seconds: only one fall_event, alarm stays
  for (int i = 0; i < 60; ++i) {
    pts.clear();
    add_lying(pts, 1, 0.0F, 2.5F, 0.2F);
    Result r = feed(d, pts, t);
    CHECK(!r.fall_event, "fall event is one-shot");
    CHECK(r.alarm, "alarm stays latched while lying");
    t += 50;
  }

  // Stand up for 3.5 s -> auto recover
  bool recovered = false;
  for (int i = 0; i < 70; ++i) {
    pts.clear();
    add_upright(pts, 1, 0.0F, 2.5F, 0.5F);
    Result r = feed(d, pts, t);
    if (!r.alarm) {
      recovered = true;
    }
    t += 50;
  }
  CHECK(recovered, "alarm auto-cleared after standing");
  CHECK(!d.alarm, "alarm clear state");
}

static void test_candidate_timing_and_clear_during_candidate()
{
  Detector d;
  init(d);
  std::vector<Point> pts;
  uint64_t t = 1000;
  for (int i = 0; i < 40; ++i) {  // 2 s upright
    pts.clear();
    add_upright(pts, 1, 0.0F, 2.5F, 0.5F);
    feed(d, pts, t);
    t += 50;
  }

  uint64_t candidate_t = 0;
  uint64_t confirm_t = 0;
  for (int i = 0; i < 80; ++i) {
    pts.clear();
    add_lying(pts, 1, 0.0F, 2.5F, 0.2F);
    if (i == 5) {
      // Pressing "clear" during the candidate phase (no latched alarm yet)
      // must be a harmless no-op.
      Result c = clear_alarm(d, t);
      CHECK(!c.alarm && !c.fall_event, "clear during candidate is a no-op");
      CHECK(c.state == STATE_CANDIDATE, "candidate survives clear");
    }
    Result r = feed(d, pts, t);
    if (candidate_t == 0 && r.state == STATE_CANDIDATE) {
      candidate_t = t;
    }
    if (r.fall_event) {
      confirm_t = t;
      break;
    }
    t += 50;
  }
  CHECK(candidate_t != 0, "candidate seen");
  CHECK(confirm_t != 0, "confirmed after clear during candidate");
  if (candidate_t != 0 && confirm_t != 0) {
    CHECK(confirm_t >= candidate_t + 1500, "confirm_hold_ms respected");
    CHECK(confirm_t <= candidate_t + 2500, "confirmation happens promptly once still");
  }
}

static void test_sit_no_alarm()
{
  Detector d;
  init(d);
  std::vector<Point> pts;
  uint64_t t = 1000;
  for (int i = 0; i < 60; ++i) {
    pts.clear();
    add_upright(pts, 1, 0.0F, 2.5F, 0.5F);
    feed(d, pts, t);
    t += 50;
  }
  // Sitting: lower centroid by 0.3m, z span still 0.6m (> max_lying_span 0.55)
  for (int i = 0; i < 100; ++i) {
    pts.clear();
    for (size_t k = 0; k < 6; ++k) {
      Point p{};
      p.x = 0.0F;
      p.y = 2.5F + 0.1F * static_cast<float>(k % 2);
      p.z = (0.0F + 0.6F * static_cast<float>(k) / 5.0F);
      p.cluster_id = 1;
      pts.push_back(p);
    }
    Result r = feed(d, pts, t);
    CHECK(!r.alarm, "sitting does not alarm");
    t += 50;
  }
}

static void test_brief_lying_cancelled()
{
  Detector d;
  init(d);
  std::vector<Point> pts;
  uint64_t t = 1000;
  for (int i = 0; i < 50; ++i) {
    pts.clear();
    add_upright(pts, 1, 0.0F, 2.5F, 0.5F);
    feed(d, pts, t);
    t += 50;
  }
  bool saw_candidate = false;
  for (int i = 0; i < 20; ++i) {  // 1.0 s lying, shorter than confirm_hold
    pts.clear();
    add_lying(pts, 1, 0.0F, 2.5F, 0.2F);
    Result r = feed(d, pts, t);
    if (r.state == STATE_CANDIDATE) saw_candidate = true;
    CHECK(!r.alarm, "not confirmed yet");
    t += 50;
  }
  CHECK(saw_candidate, "candidate seen during brief lie");
  // Back upright immediately: candidate must cancel and no alarm ever
  for (int i = 0; i < 60; ++i) {
    pts.clear();
    add_upright(pts, 1, 0.0F, 2.5F, 0.5F);
    Result r = feed(d, pts, t);
    CHECK(!r.alarm, "brief lie does not alarm after standing");
    t += 50;
  }
}

static void test_moving_not_settled()
{
  Detector d;
  init(d);
  std::vector<Point> pts;
  uint64_t t = 1000;
  for (int i = 0; i < 50; ++i) {
    pts.clear();
    add_upright(pts, 1, 0.0F, 2.5F, 0.5F);
    feed(d, pts, t);
    t += 50;
  }
  // Keeps shifting horizontally while low (0.5 s per position): candidate but
  // not confirmed until movement stops.
  for (int i = 0; i < 80; ++i) {
    pts.clear();
    const float wobble = ((i / 10) % 2 == 0) ? 0.0F : 0.8F;
    add_lying(pts, 1, wobble, 2.5F, 0.2F);
    Result r = feed(d, pts, t);
    CHECK(!r.alarm, "moving low cluster is not confirmed");
    t += 50;
  }
  // Then settles: confirms after settle window + hold.
  bool confirmed = false;
  for (int i = 0; i < 60; ++i) {
    pts.clear();
    add_lying(pts, 1, 0.0F, 2.5F, 0.2F);
    Result r = feed(d, pts, t);
    if (r.fall_event) confirmed = true;
    t += 50;
  }
  CHECK(confirmed, "confirms once lying person settles");
}

static void test_multiperson_and_manual_clear()
{
  Detector d;
  init(d);
  std::vector<Point> pts;
  uint64_t t = 1000;
  // Two upright people, 2m apart
  for (int i = 0; i < 50; ++i) {
    pts.clear();
    add_upright(pts, 1, 0.0F, 2.5F, 0.5F);
    add_upright(pts, 2, 2.0F, 2.5F, 0.5F);
    feed(d, pts, t);
    t += 50;
  }
  // Person 1 falls; person 2 stays upright.
  bool confirmed = false;
  for (int i = 0; i < 60; ++i) {
    pts.clear();
    add_lying(pts, 1, 0.0F, 2.5F, 0.2F);
    add_upright(pts, 2, 2.0F, 2.5F, 0.5F);
    Result r = feed(d, pts, t);
    if (r.fall_event) confirmed = true;
    t += 50;
  }
  CHECK(confirmed && d.alarm, "fall of one person among two is detected");
  CHECK(std::fabs(d.alarm_x - 0.05F) < 0.3F, "alarm located at fallen person");

  // Manual clear while still lying: alarm off and must not re-trigger while lying.
  Result c = clear_alarm(d, t);
  CHECK(!c.alarm, "manual clear drops alarm");
  for (int i = 0; i < 80; ++i) {
    pts.clear();
    add_lying(pts, 1, 0.0F, 2.5F, 0.2F);
    add_upright(pts, 2, 2.0F, 2.5F, 0.5F);
    Result r = feed(d, pts, t);
    CHECK(!r.alarm && !r.fall_event, "no immediate retrigger while lying after clear");
    t += 50;
  }
  // Stand up, then fall again -> must alarm again.
  for (int i = 0; i < 40; ++i) {
    pts.clear();
    add_upright(pts, 1, 0.0F, 2.5F, 0.5F);
    add_upright(pts, 2, 2.0F, 2.5F, 0.5F);
    feed(d, pts, t);
    t += 50;
  }
  confirmed = false;
  for (int i = 0; i < 60; ++i) {
    pts.clear();
    add_lying(pts, 1, 0.0F, 2.5F, 0.2F);
    add_upright(pts, 2, 2.0F, 2.5F, 0.5F);
    Result r = feed(d, pts, t);
    if (r.fall_event) confirmed = true;
    t += 50;
  }
  CHECK(confirmed && d.alarm, "re-arms after standing and second fall");
}

static void test_second_fall_after_auto_recovery()
{
  Detector d;
  init(d);
  std::vector<Point> pts;
  uint64_t t = 1000;
  for (int i = 0; i < 40; ++i) {
    pts.clear();
    add_upright(pts, 1, 0.0F, 2.5F, 0.5F);
    feed(d, pts, t);
    t += 50;
  }
  int events = 0;
  for (int i = 0; i < 50; ++i) {
    pts.clear();
    add_lying(pts, 1, 0.0F, 2.5F, 0.2F);
    if (feed(d, pts, t).fall_event) events++;
    t += 50;
  }
  CHECK(events == 1 && d.alarm, "first fall confirmed");
  bool recovered = false;
  for (int i = 0; i < 80; ++i) {  // 4 s upright -> auto recovery
    pts.clear();
    add_upright(pts, 1, 0.0F, 2.5F, 0.5F);
    Result r = feed(d, pts, t);
    if (!r.alarm) recovered = true;
    t += 50;
  }
  CHECK(recovered && !d.alarm, "auto recovery rearms detector");
  for (int i = 0; i < 50; ++i) {
    pts.clear();
    add_lying(pts, 1, 0.0F, 2.5F, 0.2F);
    if (feed(d, pts, t).fall_event) events++;
    t += 50;
  }
  CHECK(events == 2 && d.alarm, "second fall after recovery triggers again");
}

static void test_alarm_survives_track_recycle_and_manual_clear()
{
  Detector d;
  init(d);
  std::vector<Point> pts;
  uint64_t t = 1000;
  for (int i = 0; i < 40; ++i) {
    pts.clear();
    add_upright(pts, 1, 0.0F, 2.5F, 0.5F);
    feed(d, pts, t);
    t += 50;
  }
  bool confirmed = false;
  for (int i = 0; i < 40; ++i) {
    pts.clear();
    add_lying(pts, 1, 0.0F, 2.5F, 0.2F);
    if (feed(d, pts, t).fall_event) confirmed = true;
    t += 50;
  }
  CHECK(confirmed && d.alarm, "fall confirmed before track churn");

  // The fallen person disappears; three other people show up far away.
  for (int i = 0; i < 80; ++i) {
    pts.clear();
    add_upright(pts, 2, -2.9F, 5.0F, 0.5F);
    add_upright(pts, 3, 2.9F, 5.0F, 0.5F);
    add_upright(pts, 4, 0.0F, 5.5F, 0.5F);
    Result r = feed(d, pts, t);
    CHECK(r.alarm, "latched alarm survives track recycling");
    CHECK(!r.fall_event, "new far tracks do not raise a fall event");
    t += 50;
  }
  CHECK(d.alarm, "alarm remains latched after original track expired");
  Result c = clear_alarm(d, t);
  CHECK(!c.alarm, "manual clear releases persistent alarm");
}

static void test_gaps_and_tick()
{
  Detector d;
  init(d);
  std::vector<Point> pts;
  uint64_t t = 1000;
  for (int i = 0; i < 50; ++i) {
    pts.clear();
    add_upright(pts, 1, 0.0F, 2.5F, 0.5F);
    feed(d, pts, t);
    t += 50;
  }
  // Frame loss right at lying phase: tick ages tracks, alarm should not fire on empty frames.
  for (int i = 0; i < 20; ++i) {
    pts.clear();
    add_lying(pts, 1, 0.0F, 2.5F, 0.2F);
    feed(d, pts, t);
    t += 50;
  }
  bool alarm = d.alarm;
  for (int i = 0; i < 100; ++i) {
    Result r = tick(d, t);
    if (r.alarm) alarm = true;
    t += 50;
  }
  CHECK(!alarm, "no false alarm from stale track");
  CHECK(tick(d, t).state == STATE_NO_PERSON, "tracks expired after empty frames");
  // A lying-only sequence without any upright reference must never alarm.
  for (int i = 0; i < 80; ++i) {
    pts.clear();
    add_lying(pts, 5, 0.0F, 2.5F, 0.2F);
    Result r = feed(d, pts, t);
    CHECK(!r.alarm, "no alarm without upright reference");
    t += 50;
  }
}

static void test_upright_gap_resets_history()
{
  Detector d;
  init(d);
  std::vector<Point> pts;
  uint64_t t = 1000;
  for (int i = 0; i < 20; ++i) {  // 1 s upright
    pts.clear();
    add_upright(pts, 1, 0.0F, 2.5F, 0.5F);
    feed(d, pts, t);
    t += 50;
  }
  // Track stays active but is unseen for 1.8 s (> track_reset_gap_ms 1.5 s).
  for (int i = 0; i < 36; ++i) {
    tick(d, t);
    t += 50;
  }
  CHECK(tick(d, t).state == STATE_MONITORING, "track still active after 1.8 s gap");
  // Person is now lying: stale upright history must not be used as a reference.
  for (int i = 0; i < 60; ++i) {
    pts.clear();
    add_lying(pts, 1, 0.0F, 2.5F, 0.2F);
    Result r = feed(d, pts, t);
    CHECK(!r.alarm && r.state != STATE_CANDIDATE, "stale upright reference dropped after gap");
    t += 50;
  }
  // A fresh upright phase followed by a fall still works.
  for (int i = 0; i < 40; ++i) {
    pts.clear();
    add_upright(pts, 1, 0.0F, 2.5F, 0.5F);
    feed(d, pts, t);
    t += 50;
  }
  bool confirmed = false;
  for (int i = 0; i < 50; ++i) {
    pts.clear();
    add_lying(pts, 1, 0.0F, 2.5F, 0.2F);
    if (feed(d, pts, t).fall_event) confirmed = true;
    t += 50;
  }
  CHECK(confirmed, "fresh upright reference re-arms detection");
}

static void test_sparse_noise_and_empty_frames()
{
  Detector d;
  init(d);
  Result empty = process_frame(d, nullptr, 0, 1000);
  CHECK(!empty.alarm && empty.state == STATE_NO_PERSON && empty.point_count == 0,
        "null/empty frame is safe");
  std::vector<Point> pts;
  uint64_t t = 2000;
  for (int i = 0; i < 30; ++i) {
    pts.clear();
    add_upright(pts, 1, 0.0F, 2.5F, 0.5F);
    feed(d, pts, t);
    t += 50;
  }
  // Raw point count looks like 3, but one is NaN so the valid cluster has only
  // 2 points (< min_points) and must be ignored.
  for (int i = 0; i < 60; ++i) {
    pts.clear();
    add_lying(pts, 1, 0.0F, 2.5F, 0.2F, 2);
    Point bad{};
    bad.x = std::numeric_limits<float>::quiet_NaN();
    bad.y = 2.5F;
    bad.z = 1.0F;
    bad.cluster_id = 1;
    pts.push_back(bad);
    Result r = feed(d, pts, t);
    CHECK(!r.alarm, "sub-min_points cluster cannot trigger a fall");
    CHECK(r.point_count == 3, "reported point count is raw frame count");
    t += 50;
  }
}

static uint32_t lcg_next(uint32_t &state)
{
  state = state * 1664525U + 1013904223U;
  return state;
}

static float lcg_unit(uint32_t &state)
{
  return static_cast<float>(lcg_next(state) & 0xFFFFU) / 65535.0F;
}

static void test_randomized_fuzz()
{
  Detector d;
  init(d);
  uint32_t seed = 0x12345678U;
  uint64_t t = 5000;
  const int32_t cluster_ids[] = {-2, 0, 1, 2, 3, 4, 7, 9};
  std::vector<Point> pts;
  for (int frame = 0; frame < 20000; ++frame) {
    pts.clear();
    const size_t cluster_count = lcg_next(seed) % 5;
    for (size_t c = 0; c < cluster_count; ++c) {
      const size_t point_count = 1 + lcg_next(seed) % 12;
      const float bx = lcg_unit(seed) * 22.0F - 11.0F;
      const float by = lcg_unit(seed) * 22.0F - 11.0F;
      const float bz = lcg_unit(seed) * 14.0F - 7.0F;
      const int32_t cid = cluster_ids[lcg_next(seed) % 8];
      const bool vertical = (lcg_next(seed) % 2) == 0;
      for (size_t i = 0; i < point_count; ++i) {
        Point p{};
        p.x = bx + (lcg_unit(seed) - 0.5F) * 1.2F;
        p.y = by + (lcg_unit(seed) - 0.5F) * 1.2F;
        p.z = bz + lcg_unit(seed) * (vertical ? 1.0F : 0.1F);
        p.dop_idx = static_cast<int32_t>(lcg_next(seed) % 5U) - 2;
        p.cluster_id = cid;
        const uint32_t anomaly = lcg_next(seed) % 100U;
        if (anomaly == 0) {
          p.x = std::numeric_limits<float>::quiet_NaN();
        } else if (anomaly == 1) {
          p.z = std::numeric_limits<float>::infinity();
        } else if (anomaly == 2) {
          p.y = 50.0F;
        }
        pts.push_back(p);
      }
    }
    t += 20U + lcg_next(seed) % 200U;
    const uint32_t action = lcg_next(seed) % 100U;
    Result r;
    if (action < 5U) {
      r = clear_alarm(d, t);
    } else if (action < 20U) {
      r = tick(d, t);
    } else {
      r = process_frame(d, pts.empty() ? nullptr : pts.data(), pts.size(), t);
    }
    CHECK(r.state <= STATE_CONFIRMED, "fuzz state in range");
    CHECK(r.point_count <= 4U * 12U, "fuzz point count bounded");
    CHECK(r.cluster_count <= kMaxClusters, "fuzz cluster count bounded");
    if (r.alarm) {
      CHECK(std::isfinite(r.fall_x) && std::isfinite(r.fall_y) && std::isfinite(r.fall_z),
            "alarm coordinates remain finite");
    } else {
      CHECK(r.fall_x == 0.0F && r.fall_y == 0.0F && r.fall_z == 0.0F,
            "no alarm reports zero coordinates");
    }
  }
}

static void test_frame_buffer_limits()
{
  // 102 points max per 0x0A08 frame fits kMaxFramePoints.
  CHECK(kMaxFramePoints >= 102, "frame capacity covers 0x0A08 max payload");
  CHECK(sizeof(Point) == 20, "Point layout matches wire point (20 bytes)");
}

int main()
{
  test_clusters();
  test_upright_to_fall_recover();
  test_candidate_timing_and_clear_during_candidate();
  test_sit_no_alarm();
  test_brief_lying_cancelled();
  test_moving_not_settled();
  test_multiperson_and_manual_clear();
  test_second_fall_after_auto_recovery();
  test_alarm_survives_track_recycle_and_manual_clear();
  test_gaps_and_tick();
  test_upright_gap_resets_history();
  test_sparse_noise_and_empty_frames();
  test_randomized_fuzz();
  test_frame_buffer_limits();
  if (g_failures == 0) {
    std::printf("ALL TESTS PASSED\n");
  } else {
    std::printf("%d CHECKS FAILED\n", g_failures);
  }
  return g_failures == 0 ? 0 : 1;
}
