#pragma once

// Portable fall-detection core for the 60 GHz radar point cloud (0x0A08).
//
// This file has no ESP-IDF / FreeRTOS dependencies so the state machine can
// be compiled and exercised on a host. The ESP integration layer lives in
// emotion_fall_detect.cpp.
//
// Detection idea (rule based, designed for sparse point clouds):
//   1. Group points by cluster_id and keep clusters with at least
//      `min_points` points. Clusters are associated to up to kMaxTracks
//      tracks by nearest horizontal centroid (multi-person safe).
//   2. A track remembers upright samples (vertical span >= min_upright_span_m)
//      for `drop_window_ms`. A fall candidate starts when:
//        - there is a recent upright reference in the window,
//        - the centroid z dropped by at least `min_drop_m`, and
//        - the vertical span collapsed (<= max_lying_span_m and
//          <= reference span * max_span_ratio).
//   3. The candidate is confirmed as a fall after it stays lying for at least
//      `confirm_hold_ms` and the centroid settles (3D displacement over
//      `settle_window_ms` <= settle_disp_m).
//   4. The alarm stays latched until the tracked subject is upright again for
//      `recover_hold_ms` (centroid risen by `recover_rise_m`) or the caller
//      invokes clear_alarm(). After clear_alarm() a track must be seen upright
//      again before it may raise a new candidate.

#include <cstddef>
#include <cstdint>

namespace emotion_fall {

/** Radar point in meters; dop_idx and cluster_id pass through from 0x0A08. */
struct Point {
  float x;
  float y;
  float z;
  int32_t dop_idx;
  int32_t cluster_id;
};

enum State : uint8_t {
  STATE_NO_PERSON = 0,
  STATE_MONITORING = 1,
  STATE_CANDIDATE = 2,
  STATE_CONFIRMED = 3,
};

enum Transition : uint8_t {
  TRANSITION_NONE = 0,
  TRANSITION_CANDIDATE = 1,
  TRANSITION_CANCELLED = 2,
  TRANSITION_CONFIRMED = 3,
  TRANSITION_RECOVERED = 4,
};

/** Tunable parameters. Distances in meters, times in milliseconds. */
struct Config {
  // Time windows
  uint32_t drop_window_ms = 2500;       // lookback for the upright reference
  uint32_t confirm_hold_ms = 1500;      // continuous lying time before alarm
  uint32_t settle_window_ms = 800;      // motion window for the stillness test
  uint32_t recover_hold_ms = 3000;      // continuous upright time to auto-clear
  uint32_t track_timeout_ms = 3000;     // drop a track unseen for this long
  uint32_t candidate_gap_ms = 1500;     // cancel candidate when unseen longer
  uint32_t track_reset_gap_ms = 1500;   // reset history after a long gap
  uint32_t history_interval_ms = 100;   // history sampling period
  // Geometry
  float min_upright_span_m = 0.65F;     // z span that counts as upright
  float max_lying_span_m = 0.55F;       // z span allowed while lying
  float max_span_ratio = 0.80F;         // lying span <= upright span * ratio
  float min_drop_m = 0.45F;             // centroid z drop to start a candidate
  float settle_disp_m = 0.20F;          // max 3D centroid motion while settling
  float recover_rise_m = 0.35F;         // rise above fallen centroid to recover
  float assoc_gate_m = 1.20F;           // horizontal track association gate
  // Point validation and clustering
  uint32_t min_points = 3;
  float min_x = -10.0F;
  float max_x = 10.0F;
  float min_y = -10.0F;
  float max_y = 10.0F;
  float min_z = -6.0F;
  float max_z = 6.0F;
};

constexpr size_t kMaxTracks = 3;
constexpr size_t kMaxClusters = 8;
constexpr size_t kHistoryLength = 40;
constexpr size_t kMaxFramePoints = 128;

struct ClusterFeature {
  int32_t id = 0;
  uint32_t count = 0;
  float cx = 0.0F;
  float cy = 0.0F;
  float cz = 0.0F;
  float z_min = 0.0F;
  float z_max = 0.0F;
  float z_span = 0.0F;
  float x_span = 0.0F;
  float y_span = 0.0F;
  float moving_ratio = 0.0F;
};

struct HistorySample {
  uint64_t t_ms = 0;
  float cx = 0.0F;
  float cy = 0.0F;
  float cz = 0.0F;
  float z_span = 0.0F;
  bool upright = false;
};

struct Track {
  bool active = false;
  bool suppress_candidate = true;
  State state = STATE_MONITORING;
  uint32_t matches = 0;
  uint64_t last_seen_ms = 0;
  uint64_t candidate_start_ms = 0;
  uint64_t upright_since_ms = 0;
  float last_x = 0.0F;
  float last_y = 0.0F;
  float last_z = 0.0F;
  float fall_ref_cz = 0.0F;
  float fall_ref_span = 0.0F;
  float alarm_cz = 0.0F;
  uint8_t history_next = 0;
  uint8_t history_count = 0;
  HistorySample history[kHistoryLength];
};

struct Detector {
  Config cfg;
  Track tracks[kMaxTracks];
  bool alarm = false;
  int8_t alarm_track = -1;
  float alarm_x = 0.0F;
  float alarm_y = 0.0F;
  float alarm_z = 0.0F;
  uint32_t last_point_count = 0;
  uint32_t last_cluster_count = 0;
};

struct Result {
  bool alarm = false;
  State state = STATE_NO_PERSON;
  bool fall_event = false;
  Transition transition = TRANSITION_NONE;
  float fall_x = 0.0F;
  float fall_y = 0.0F;
  float fall_z = 0.0F;
  uint32_t point_count = 0;
  uint32_t cluster_count = 0;
  uint8_t active_tracks = 0;
};

Config default_config();
void init(Detector &detector, const Config *config = nullptr);

/** Feed one point-cloud frame (points may be null when count == 0). */
Result process_frame(Detector &detector, const Point *points, size_t count, uint64_t now_ms);

/** Age tracks while no frame is arriving. */
Result tick(Detector &detector, uint64_t now_ms);

/** Clear a latched alarm (manual button). Tracks need a fresh upright frame to re-arm. */
Result clear_alarm(Detector &detector, uint64_t now_ms);

/** Group valid points by cluster_id, filter small clusters and sort by size (descending). */
size_t extract_clusters(const Point *points, size_t count, const Config &config,
                        ClusterFeature *out, size_t max_out);

}  // namespace emotion_fall
