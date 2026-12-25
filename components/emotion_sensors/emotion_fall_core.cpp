#include "emotion_fall_core.h"

#include <cmath>

namespace emotion_fall {
namespace {

struct ClusterAccumulator {
  int32_t id;
  uint32_t count;
  float sum_x;
  float sum_y;
  float sum_z;
  float min_x;
  float max_x;
  float min_y;
  float max_y;
  float min_z;
  float max_z;
  uint32_t moving;
};

bool is_valid_point(const Point &p, const Config &cfg)
{
  if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
    return false;
  }
  if (p.x < cfg.min_x || p.x > cfg.max_x) {
    return false;
  }
  if (p.y < cfg.min_y || p.y > cfg.max_y) {
    return false;
  }
  if (p.z < cfg.min_z || p.z > cfg.max_z) {
    return false;
  }
  return true;
}

void push_history(Track &track, const HistorySample &sample)
{
  track.history[track.history_next] = sample;
  track.history_next = static_cast<uint8_t>((track.history_next + 1U) % kHistoryLength);
  if (track.history_count < kHistoryLength) {
    track.history_count++;
  }
}

const HistorySample *newest_history(const Track &track)
{
  if (track.history_count == 0) {
    return nullptr;
  }
  const size_t index = (track.history_next + kHistoryLength - 1U) % kHistoryLength;
  return &track.history[index];
}

bool find_upright_reference(const Track &track, uint64_t now_ms, const Config &cfg,
                            float &ref_cz, float &ref_span)
{
  bool found = false;
  for (size_t i = 0; i < track.history_count; ++i) {
    const HistorySample &sample = track.history[i];
    if (!sample.upright || sample.t_ms > now_ms) {
      continue;
    }
    if (now_ms - sample.t_ms > cfg.drop_window_ms) {
      continue;
    }
    if (!found || sample.cz > ref_cz) {
      found = true;
      ref_cz = sample.cz;
      ref_span = sample.z_span;
    }
  }
  return found;
}

bool motion_settled(const Track &track, const ClusterFeature &feature, uint64_t now_ms,
                    const Config &cfg)
{
  // Compare the current centroid against every history sample inside the
  // settle window (not just one sample, which could alias periodic sway).
  // Also require history to cover most of the window so a freshly reset
  // track cannot confirm immediately.
  uint64_t oldest_age = 0;
  bool any = false;
  for (size_t i = 0; i < track.history_count; ++i) {
    const HistorySample &sample = track.history[i];
    if (sample.t_ms > now_ms) {
      continue;
    }
    const uint64_t age = now_ms - sample.t_ms;
    if (age > cfg.settle_window_ms) {
      continue;
    }
    any = true;
    if (age > oldest_age) {
      oldest_age = age;
    }
    const float dx = feature.cx - sample.cx;
    const float dy = feature.cy - sample.cy;
    const float dz = feature.cz - sample.cz;
    if (dx * dx + dy * dy + dz * dz > cfg.settle_disp_m * cfg.settle_disp_m) {
      return false;
    }
  }
  if (!any) {
    return false;
  }
  return oldest_age * 4U >= cfg.settle_window_ms * 3U;
}

bool is_lying_posture(const ClusterFeature &feature, float ref_cz, float ref_span,
                      const Config &cfg)
{
  if (feature.z_span > cfg.max_lying_span_m) {
    return false;
  }
  if (feature.z_span > ref_span * cfg.max_span_ratio) {
    return false;
  }
  return feature.cz <= ref_cz - cfg.min_drop_m;
}

void confirm_fall(Detector &detector, size_t track_index, Track &track,
                  const ClusterFeature &feature, Transition &transition)
{
  track.state = STATE_CONFIRMED;
  track.alarm_cz = feature.cz;
  track.candidate_start_ms = 0;
  track.upright_since_ms = 0;
  transition = TRANSITION_CONFIRMED;
  if (!detector.alarm) {
    detector.alarm = true;
    detector.alarm_track = static_cast<int8_t>(track_index);
    detector.alarm_x = feature.cx;
    detector.alarm_y = feature.cy;
    detector.alarm_z = feature.cz;
  }
}

void update_track(Detector &detector, size_t track_index, const ClusterFeature &feature,
                  uint64_t now_ms, Transition &transition)
{
  const Config &cfg = detector.cfg;
  Track &track = detector.tracks[track_index];

  if (track.last_seen_ms != 0 && now_ms > track.last_seen_ms &&
      now_ms - track.last_seen_ms > cfg.track_reset_gap_ms) {
    // Long gap: stale history must not be used as an upright reference.
    if (track.state == STATE_CANDIDATE) {
      track.state = STATE_MONITORING;
      transition = TRANSITION_CANCELLED;
    }
    track.history_next = 0;
    track.history_count = 0;
    track.candidate_start_ms = 0;
    track.upright_since_ms = 0;
    track.matches = 0;
  }

  track.active = true;
  track.matches++;
  track.last_seen_ms = now_ms;
  track.last_x = feature.cx;
  track.last_y = feature.cy;
  track.last_z = feature.cz;

  const bool upright = feature.z_span >= cfg.min_upright_span_m;
  if (upright) {
    track.suppress_candidate = false;
  }

  bool push = (track.history_count == 0);
  if (!push) {
    const HistorySample *newest = newest_history(track);
    if (newest != nullptr && now_ms >= newest->t_ms + cfg.history_interval_ms) {
      push = true;
    }
  }
  if (push) {
    HistorySample sample;
    sample.t_ms = now_ms;
    sample.cx = feature.cx;
    sample.cy = feature.cy;
    sample.cz = feature.cz;
    sample.z_span = feature.z_span;
    sample.upright = upright;
    push_history(track, sample);
  }

  if (track.state == STATE_CONFIRMED) {
    const bool standing_again = upright && feature.cz >= track.alarm_cz + cfg.recover_rise_m;
    if (!standing_again) {
      track.upright_since_ms = 0;
      return;
    }
    if (track.upright_since_ms == 0 || now_ms < track.upright_since_ms) {
      track.upright_since_ms = now_ms;
    }
    if (now_ms - track.upright_since_ms >= cfg.recover_hold_ms) {
      track.state = STATE_MONITORING;
      track.upright_since_ms = 0;
      track.candidate_start_ms = 0;
      transition = TRANSITION_RECOVERED;
      if (detector.alarm_track == static_cast<int8_t>(track_index)) {
        detector.alarm = false;
        detector.alarm_track = -1;
        detector.alarm_x = detector.alarm_y = detector.alarm_z = 0.0F;
      }
    }
    return;
  }

  if (track.state == STATE_CANDIDATE) {
    if (!is_lying_posture(feature, track.fall_ref_cz, track.fall_ref_span, cfg)) {
      track.state = STATE_MONITORING;
      track.candidate_start_ms = 0;
      track.upright_since_ms = 0;
      transition = TRANSITION_CANCELLED;
      return;
    }
    if (now_ms >= track.candidate_start_ms &&
        now_ms - track.candidate_start_ms >= cfg.confirm_hold_ms &&
        motion_settled(track, feature, now_ms, cfg)) {
      confirm_fall(detector, track_index, track, feature, transition);
    }
    return;
  }

  // STATE_MONITORING
  float ref_cz = 0.0F;
  float ref_span = 0.0F;
  if (track.suppress_candidate ||
      !find_upright_reference(track, now_ms, cfg, ref_cz, ref_span)) {
    return;
  }
  if (!is_lying_posture(feature, ref_cz, ref_span, cfg)) {
    return;
  }
  track.state = STATE_CANDIDATE;
  track.candidate_start_ms = now_ms;
  track.fall_ref_cz = ref_cz;
  track.fall_ref_span = ref_span;
  track.upright_since_ms = 0;
  transition = TRANSITION_CANDIDATE;
}

int choose_track_slot(Detector &detector, const bool *matched)
{
  for (size_t i = 0; i < kMaxTracks; ++i) {
    if (!detector.tracks[i].active) {
      return static_cast<int>(i);
    }
  }
  int victim = -1;
  for (size_t i = 0; i < kMaxTracks; ++i) {
    const Track &track = detector.tracks[i];
    if (matched[i] || track.state == STATE_CONFIRMED) {
      // Never recycle a track that already consumed a cluster this frame or
      // holds the latched alarm.
      continue;
    }
    if (victim < 0 || track.last_seen_ms < detector.tracks[victim].last_seen_ms) {
      victim = static_cast<int>(i);
    }
  }
  if (victim >= 0) {
    if (detector.alarm_track == static_cast<int8_t>(victim)) {
      detector.alarm_track = -1;
    }
    detector.tracks[victim] = Track{};
  }
  return victim;
}

void mark_track_unmatched(Detector &detector, size_t track_index, uint64_t now_ms,
                          Transition &transition)
{
  Track &track = detector.tracks[track_index];
  if (!track.active || now_ms < track.last_seen_ms) {
    return;
  }
  const uint64_t age = now_ms - track.last_seen_ms;
  if (age > detector.cfg.track_timeout_ms) {
    if (detector.alarm_track == static_cast<int8_t>(track_index)) {
      // Keep the latched alarm; the subject vanished from the point cloud,
      // so auto-recovery is no longer possible (manual clear required).
      detector.alarm_track = -1;
    }
    track = Track{};
    return;
  }
  if (track.state == STATE_CANDIDATE && age > detector.cfg.candidate_gap_ms) {
    track.state = STATE_MONITORING;
    track.candidate_start_ms = 0;
    track.upright_since_ms = 0;
    transition = TRANSITION_CANCELLED;
  }
}

Result build_result(const Detector &detector)
{
  Result result;
  result.alarm = detector.alarm;
  result.point_count = detector.last_point_count;
  result.cluster_count = detector.last_cluster_count;
  if (detector.alarm) {
    result.fall_x = detector.alarm_x;
    result.fall_y = detector.alarm_y;
    result.fall_z = detector.alarm_z;
  }
  bool any_candidate = false;
  uint8_t active = 0;
  for (size_t i = 0; i < kMaxTracks; ++i) {
    const Track &track = detector.tracks[i];
    if (!track.active) {
      continue;
    }
    active++;
    if (track.state == STATE_CANDIDATE) {
      any_candidate = true;
    }
  }
  result.active_tracks = active;
  if (detector.alarm) {
    result.state = STATE_CONFIRMED;
  } else if (any_candidate) {
    result.state = STATE_CANDIDATE;
  } else if (active > 0) {
    result.state = STATE_MONITORING;
  } else {
    result.state = STATE_NO_PERSON;
  }
  return result;
}

}  // namespace

Config default_config()
{
  return Config{};
}

void init(Detector &detector, const Config *config)
{
  detector = Detector{};
  detector.cfg = config != nullptr ? *config : Config{};
}

Result process_frame(Detector &detector, const Point *points, size_t count, uint64_t now_ms)
{
  const bool alarm_before = detector.alarm;
  Transition transition = TRANSITION_NONE;

  ClusterFeature clusters[kMaxClusters];
  const size_t cluster_count = extract_clusters(points, count, detector.cfg, clusters,
                                                kMaxClusters);
  detector.last_point_count = static_cast<uint32_t>(count);
  detector.last_cluster_count = static_cast<uint32_t>(cluster_count);

  bool matched[kMaxTracks] = {};
  for (size_t c = 0; c < cluster_count; ++c) {
    const ClusterFeature &feature = clusters[c];
    int best = -1;
    float best_dist2 = 0.0F;
    for (size_t t = 0; t < kMaxTracks; ++t) {
      const Track &track = detector.tracks[t];
      if (!track.active || matched[t]) {
        continue;
      }
      if (now_ms < track.last_seen_ms ||
          now_ms - track.last_seen_ms > detector.cfg.track_timeout_ms) {
        continue;
      }
      const float dx = feature.cx - track.last_x;
      const float dy = feature.cy - track.last_y;
      const float dist2 = dx * dx + dy * dy;
      const float gate2 = detector.cfg.assoc_gate_m * detector.cfg.assoc_gate_m;
      if (dist2 <= gate2 && (best < 0 || dist2 < best_dist2)) {
        best = static_cast<int>(t);
        best_dist2 = dist2;
      }
    }
    if (best < 0) {
      best = choose_track_slot(detector, matched);
      if (best < 0) {
        continue;
      }
    }
    matched[best] = true;
    update_track(detector, static_cast<size_t>(best), feature, now_ms, transition);
  }

  for (size_t t = 0; t < kMaxTracks; ++t) {
    if (detector.tracks[t].active && !matched[t]) {
      mark_track_unmatched(detector, t, now_ms, transition);
    }
  }

  Result result = build_result(detector);
  result.fall_event = detector.alarm && !alarm_before;
  result.transition = transition;
  return result;
}

Result tick(Detector &detector, uint64_t now_ms)
{
  Transition transition = TRANSITION_NONE;
  for (size_t t = 0; t < kMaxTracks; ++t) {
    if (detector.tracks[t].active) {
      mark_track_unmatched(detector, t, now_ms, transition);
    }
  }
  Result result = build_result(detector);
  result.transition = transition;
  return result;
}

Result clear_alarm(Detector &detector, uint64_t now_ms)
{
  (void) now_ms;
  detector.alarm = false;
  detector.alarm_track = -1;
  detector.alarm_x = detector.alarm_y = detector.alarm_z = 0.0F;
  for (size_t t = 0; t < kMaxTracks; ++t) {
    Track &track = detector.tracks[t];
    if (track.active && track.state == STATE_CONFIRMED) {
      track.state = STATE_MONITORING;
      track.candidate_start_ms = 0;
      track.upright_since_ms = 0;
      // Require a fresh upright frame before another fall may be raised, so a
      // person still lying down cannot immediately re-trigger the alarm.
      track.suppress_candidate = true;
    }
  }
  Result result = build_result(detector);
  result.transition = TRANSITION_NONE;
  return result;
}

size_t extract_clusters(const Point *points, size_t count, const Config &config,
                        ClusterFeature *out, size_t max_out)
{
  if (points == nullptr || out == nullptr || max_out == 0) {
    return 0;
  }

  ClusterAccumulator accumulators[kMaxClusters] = {};
  size_t accumulator_count = 0;
  for (size_t i = 0; i < count; ++i) {
    const Point &p = points[i];
    if (!is_valid_point(p, config)) {
      continue;
    }
    size_t index = accumulator_count;
    for (size_t j = 0; j < accumulator_count; ++j) {
      if (accumulators[j].id == p.cluster_id) {
        index = j;
        break;
      }
    }
    if (index == accumulator_count) {
      if (accumulator_count >= kMaxClusters) {
        continue;
      }
      ClusterAccumulator &fresh = accumulators[accumulator_count++];
      fresh.id = p.cluster_id;
      fresh.count = 0;
      fresh.sum_x = fresh.sum_y = fresh.sum_z = 0.0F;
      fresh.moving = 0;
      fresh.min_x = fresh.max_x = p.x;
      fresh.min_y = fresh.max_y = p.y;
      fresh.min_z = fresh.max_z = p.z;
    }
    ClusterAccumulator &acc = accumulators[index];
    if (acc.count > 0) {
      if (p.x < acc.min_x) acc.min_x = p.x;
      if (p.x > acc.max_x) acc.max_x = p.x;
      if (p.y < acc.min_y) acc.min_y = p.y;
      if (p.y > acc.max_y) acc.max_y = p.y;
      if (p.z < acc.min_z) acc.min_z = p.z;
      if (p.z > acc.max_z) acc.max_z = p.z;
    }
    acc.count++;
    acc.sum_x += p.x;
    acc.sum_y += p.y;
    acc.sum_z += p.z;
    if (p.dop_idx != 0) {
      acc.moving++;
    }
  }

  ClusterFeature features[kMaxClusters];
  size_t feature_count = 0;
  for (size_t j = 0; j < accumulator_count; ++j) {
    const ClusterAccumulator &acc = accumulators[j];
    if (acc.count < config.min_points) {
      continue;
    }
    ClusterFeature &f = features[feature_count++];
    f.id = acc.id;
    f.count = acc.count;
    const float inv = 1.0F / static_cast<float>(acc.count);
    f.cx = acc.sum_x * inv;
    f.cy = acc.sum_y * inv;
    f.cz = acc.sum_z * inv;
    f.z_min = acc.min_z;
    f.z_max = acc.max_z;
    f.z_span = acc.max_z - acc.min_z;
    f.x_span = acc.max_x - acc.min_x;
    f.y_span = acc.max_y - acc.min_y;
    f.moving_ratio = static_cast<float>(acc.moving) * inv;
  }

  // Sort descending by point count (insertion sort on a small fixed array).
  for (size_t i = 1; i < feature_count; ++i) {
    const ClusterFeature key = features[i];
    size_t j = i;
    while (j > 0 && features[j - 1].count < key.count) {
      features[j] = features[j - 1];
      --j;
    }
    features[j] = key;
  }

  const size_t result_count = feature_count < max_out ? feature_count : max_out;
  for (size_t i = 0; i < result_count; ++i) {
    out[i] = features[i];
  }
  return result_count;
}

}  // namespace emotion_fall
