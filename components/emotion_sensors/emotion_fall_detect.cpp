#include "emotion_fall_detect.h"

#include "emotion_fall_core.h"
#include "emotion_radar.h"

#if EMOTION_RADAR_ENABLE_SPI_POINT_CLOUD

#include <cmath>
#include <cstring>
#include <inttypes.h>

#include <esp_heap_caps.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

namespace {

constexpr char kTag[] = "emotion_fall";

constexpr size_t kSlotCount = 3;
constexpr UBaseType_t kQueueDepth = 3;
constexpr uint32_t kIdleTickMs = 100;
constexpr uint32_t kTaskStackSize = 4096;
constexpr UBaseType_t kTaskPriority = 1;
constexpr uint64_t kDiagPeriodMs = 1000;
constexpr uint64_t kFpsWindowMs = 1000;
constexpr uint64_t kFrameStaleMs = 2000;

static_assert(emotion_fall::kMaxFramePoints >= 128,
              "fall detector frame slots must hold the 0x0A08 payload maximum");
static_assert(emotion_fall::kMaxFramePoints == EMOTION_FALL_MAX_FRAME_POINTS,
              "snapshot buffer must match the core frame capacity");

struct FrameSlot {
  emotion_fall::Point points[emotion_fall::kMaxFramePoints];
  size_t count;
  uint64_t timestamp_ms;
};

FrameSlot *s_slots = nullptr;
emotion_fall::Detector *s_detector = nullptr;
QueueHandle_t s_frame_queue = nullptr;
TaskHandle_t s_task = nullptr;
emotion_fall_notify_cb_t s_notify = nullptr;
void *s_notify_ctx = nullptr;

// Callback-to-task handoff: the SPI parser task takes a free slot, copies the
// frame into it and queues the slot index; the detector task processes it and
// returns the slot to the free list. No allocation and no algorithm in the
// callback.
portMUX_TYPE s_mailbox_lock = portMUX_INITIALIZER_UNLOCKED;
uint8_t s_free_slots[kSlotCount];
size_t s_free_count = 0;

portMUX_TYPE s_status_lock = portMUX_INITIALIZER_UNLOCKED;
emotion_fall_status_t s_status = {};

portMUX_TYPE s_flag_lock = portMUX_INITIALIZER_UNLOCKED;
bool s_clear_requested = false;
uint32_t s_frames_dropped = 0;

// Synthetic fall scenario (POST /fall/simulate). The web task only sets the
// request; the detector task replaces live frames with synthetic ones until the
// scenario finishes.
constexpr size_t kSimPointCount = 24;
constexpr uint32_t kSimFrameMs = 50;

portMUX_TYPE s_sim_lock = portMUX_INITIALIZER_UNLOCKED;
bool s_sim_requested = false;
bool s_sim_auto_recover = true;

// Latest processed point-cloud frame snapshot for the /pointcloud endpoint.
portMUX_TYPE s_frame_lock = portMUX_INITIALIZER_UNLOCKED;
emotion_fall_point_t *s_latest_points = nullptr;
emotion_fall_frame_info_t s_latest_info = {};

// Runtime-tunable detector thresholds.  The web task only touches the
// pending slot; the detector task applies it before the next frame.
portMUX_TYPE s_config_lock = portMUX_INITIALIZER_UNLOCKED;
emotion_fall::Config s_active_config;
emotion_fall::Config s_pending_config;
bool s_has_pending_config = false;

void note_frame_dropped()
{
  portENTER_CRITICAL(&s_flag_lock);
  s_frames_dropped++;
  portEXIT_CRITICAL(&s_flag_lock);
}

uint32_t read_frames_dropped()
{
  portENTER_CRITICAL(&s_flag_lock);
  const uint32_t value = s_frames_dropped;
  portEXIT_CRITICAL(&s_flag_lock);
  return value;
}

void request_clear()
{
  portENTER_CRITICAL(&s_flag_lock);
  s_clear_requested = true;
  portEXIT_CRITICAL(&s_flag_lock);
}

bool take_clear_request()
{
  portENTER_CRITICAL(&s_flag_lock);
  const bool requested = s_clear_requested;
  s_clear_requested = false;
  portEXIT_CRITICAL(&s_flag_lock);
  return requested;
}

bool take_sim_request(bool *auto_recover)
{
  portENTER_CRITICAL(&s_sim_lock);
  const bool requested = s_sim_requested;
  if (requested) {
    *auto_recover = s_sim_auto_recover;
    s_sim_requested = false;
  }
  portEXIT_CRITICAL(&s_sim_lock);
  return requested;
}

struct SimPlan {
  uint32_t stand_ms;
  uint32_t drop_ms;
  uint32_t lie_ms;
  uint32_t rise_ms;
  uint32_t recover_ms;
  uint32_t total_ms;
};

SimPlan make_sim_plan(const emotion_fall::Config &cfg, bool auto_recover)
{
  SimPlan p = {};
  p.stand_ms = 1200;
  p.drop_ms = 350;
  p.lie_ms = (cfg.confirm_hold_ms > cfg.settle_window_ms ? cfg.confirm_hold_ms : cfg.settle_window_ms) + 700;
  if (p.lie_ms < 1800) {
    p.lie_ms = 1800;
  }
  p.rise_ms = auto_recover ? 350 : 0;
  p.recover_ms = auto_recover ? cfg.recover_hold_ms + 600 : 0;
  p.total_ms = p.stand_ms + p.drop_ms + p.lie_ms + p.rise_ms + p.recover_ms;
  return p;
}

float smoothstep(float v)
{
  if (v <= 0.0F) {
    return 0.0F;
  }
  if (v >= 1.0F) {
    return 1.0F;
  }
  return v * v * (3.0F - 2.0F * v);
}

// Build one synthetic point-cloud frame: mix=0 is an upright person (column at
// y=2.0 m, z 0.08..1.80 m), mix=1 is a person lying still on the floor along y
// (y 1.55..2.65 m, z 0.06..0.24 m).  A single cluster keeps track association
// trivial while satisfying the default upright / lying / drop thresholds.
size_t build_sim_frame(const SimPlan &plan, uint32_t elapsed, emotion_fall::Point *out, size_t max_points)
{
  size_t count = kSimPointCount < max_points ? kSimPointCount : max_points;
  if (count == 0) {
    return 0;
  }
  float mix = 0.0F;
  uint32_t t = elapsed;
  if (t < plan.stand_ms) {
    mix = 0.0F;
  } else if (t < plan.stand_ms + plan.drop_ms) {
    mix = smoothstep(static_cast<float>(t - plan.stand_ms) / static_cast<float>(plan.drop_ms));
  } else if (t < plan.stand_ms + plan.drop_ms + plan.lie_ms) {
    mix = 1.0F;
  } else if (plan.rise_ms > 0 && t < plan.stand_ms + plan.drop_ms + plan.lie_ms + plan.rise_ms) {
    float u = static_cast<float>(t - plan.stand_ms - plan.drop_ms - plan.lie_ms) /
              static_cast<float>(plan.rise_ms);
    mix = 1.0F - smoothstep(u);
  } else {
    mix = 0.0F;
  }
  const float fi_step = 1.0F / static_cast<float>(count > 1 ? count - 1 : 1);
  for (size_t i = 0; i < count; ++i) {
    const float fi = static_cast<float>(i) * fi_step;
    const float sx = 0.04F * sinf(static_cast<float>(i) * 1.7F);
    const float sy = 2.00F + 0.03F * cosf(static_cast<float>(i) * 1.1F);
    const float sz = 0.08F + fi * 1.72F;
    const float lx = 0.05F * sinf(static_cast<float>(i) * 1.3F);
    const float ly = 1.55F + fi * 1.10F;
    const float lz = 0.06F + 0.06F * static_cast<float>(i % 4);
    out[i].x = sx + (lx - sx) * mix;
    out[i].y = sy + (ly - sy) * mix;
    out[i].z = sz + (lz - sz) * mix;
    out[i].dop_idx = mix > 0.75F ? -1 : -3;
    out[i].cluster_id = 1;
  }
  return count;
}

// Task-local diagnostics / publish bookkeeping (only touched by the detector task).
bool s_has_published = false;
emotion_fall_state_t s_pub_state = EMOTION_FALL_STATE_NO_PERSON;
bool s_pub_alarm = false;
uint32_t s_pub_points = 0;
float s_pub_fps = 0.0F;
uint32_t s_pub_dropped = 0;
uint64_t s_last_diag_ms = 0;

uint64_t s_fps_window_start_ms = 0;
uint32_t s_fps_window_frames = 0;
float s_current_fps = 0.0F;
uint32_t s_current_points = 0;
uint64_t s_last_frame_ms = 0;

uint64_t now_ms()
{
  return static_cast<uint64_t>(esp_timer_get_time() / 1000);
}

void *alloc_prefer_psram(size_t size)
{
  void *ptr = heap_caps_malloc(size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (ptr == nullptr) {
    ptr = heap_caps_malloc(size, MALLOC_CAP_8BIT);
  }
  return ptr;
}

emotion_fall_state_t to_public_state(emotion_fall::State state)
{
  switch (state) {
    case emotion_fall::STATE_MONITORING:
      return EMOTION_FALL_STATE_MONITORING;
    case emotion_fall::STATE_CANDIDATE:
      return EMOTION_FALL_STATE_CANDIDATE;
    case emotion_fall::STATE_CONFIRMED:
      return EMOTION_FALL_STATE_CONFIRMED;
    case emotion_fall::STATE_NO_PERSON:
    default:
      return EMOTION_FALL_STATE_NO_PERSON;
  }
}

void release_slot(int index)
{
  if (index < 0 || static_cast<size_t>(index) >= kSlotCount) {
    return;
  }
  portENTER_CRITICAL(&s_mailbox_lock);
  if (s_free_count < kSlotCount) {
    s_free_slots[s_free_count++] = static_cast<uint8_t>(index);
  }
  portEXIT_CRITICAL(&s_mailbox_lock);
}

void to_c_config(const emotion_fall::Config &src, emotion_fall_config_t *dst)
{
  dst->drop_window_ms = src.drop_window_ms;
  dst->confirm_hold_ms = src.confirm_hold_ms;
  dst->settle_window_ms = src.settle_window_ms;
  dst->recover_hold_ms = src.recover_hold_ms;
  dst->track_timeout_ms = src.track_timeout_ms;
  dst->candidate_gap_ms = src.candidate_gap_ms;
  dst->track_reset_gap_ms = src.track_reset_gap_ms;
  dst->history_interval_ms = src.history_interval_ms;
  dst->min_upright_span_m = src.min_upright_span_m;
  dst->max_lying_span_m = src.max_lying_span_m;
  dst->max_span_ratio = src.max_span_ratio;
  dst->min_drop_m = src.min_drop_m;
  dst->settle_disp_m = src.settle_disp_m;
  dst->recover_rise_m = src.recover_rise_m;
  dst->assoc_gate_m = src.assoc_gate_m;
  dst->min_points = src.min_points;
}

void from_c_config(const emotion_fall_config_t &src, emotion_fall::Config *dst)
{
  dst->drop_window_ms = src.drop_window_ms;
  dst->confirm_hold_ms = src.confirm_hold_ms;
  dst->settle_window_ms = src.settle_window_ms;
  dst->recover_hold_ms = src.recover_hold_ms;
  dst->track_timeout_ms = src.track_timeout_ms;
  dst->candidate_gap_ms = src.candidate_gap_ms;
  dst->track_reset_gap_ms = src.track_reset_gap_ms;
  dst->history_interval_ms = src.history_interval_ms;
  dst->min_upright_span_m = src.min_upright_span_m;
  dst->max_lying_span_m = src.max_lying_span_m;
  dst->max_span_ratio = src.max_span_ratio;
  dst->min_drop_m = src.min_drop_m;
  dst->settle_disp_m = src.settle_disp_m;
  dst->recover_rise_m = src.recover_rise_m;
  dst->assoc_gate_m = src.assoc_gate_m;
  dst->min_points = src.min_points;
}

bool valid_config(const emotion_fall_config_t &c)
{
  const auto u_range = [](uint32_t v, uint32_t lo, uint32_t hi) {
    return v >= lo && v <= hi;
  };
  const auto f_range = [](float v, float lo, float hi) {
    return std::isfinite(v) && v >= lo && v <= hi;
  };
  return u_range(c.drop_window_ms, 200, 10000) &&
         u_range(c.confirm_hold_ms, 100, 10000) &&
         u_range(c.settle_window_ms, 100, 5000) &&
         u_range(c.recover_hold_ms, 200, 20000) &&
         u_range(c.track_timeout_ms, 500, 20000) &&
         u_range(c.candidate_gap_ms, 100, 10000) &&
         u_range(c.track_reset_gap_ms, 100, 10000) &&
         u_range(c.history_interval_ms, 20, 500) &&
         f_range(c.min_upright_span_m, 0.20F, 2.00F) &&
         f_range(c.max_lying_span_m, 0.10F, 1.50F) &&
         f_range(c.max_span_ratio, 0.20F, 1.00F) &&
         f_range(c.min_drop_m, 0.10F, 2.00F) &&
         f_range(c.settle_disp_m, 0.02F, 2.00F) &&
         f_range(c.recover_rise_m, 0.05F, 2.00F) &&
         f_range(c.assoc_gate_m, 0.20F, 3.00F) &&
         u_range(c.min_points, 1, 32);
}

void store_latest_frame(const emotion_fall::Point *points, size_t count, uint64_t timestamp_ms,
                        const emotion_fall::Result &result)
{
  if (s_latest_points == nullptr) {
    return;
  }
  const size_t copy_count = count < emotion_fall::kMaxFramePoints ? count
                                                                  : emotion_fall::kMaxFramePoints;
  portENTER_CRITICAL(&s_frame_lock);
  for (size_t i = 0; i < copy_count; ++i) {
    s_latest_points[i].x = points[i].x;
    s_latest_points[i].y = points[i].y;
    s_latest_points[i].z = points[i].z;
    s_latest_points[i].dop_idx = points[i].dop_idx;
    s_latest_points[i].cluster_id = points[i].cluster_id;
  }
  s_latest_info.seq++;
  s_latest_info.timestamp_ms = timestamp_ms;
  s_latest_info.point_count = static_cast<uint32_t>(copy_count);
  s_latest_info.active_tracks = result.active_tracks;
  s_latest_info.state = to_public_state(result.state);
  s_latest_info.alarm = result.alarm;
  portEXIT_CRITICAL(&s_frame_lock);
}

void apply_pending_config()
{
  emotion_fall::Config next;
  bool apply = false;
  portENTER_CRITICAL(&s_config_lock);
  if (s_has_pending_config) {
    next = s_pending_config;
    s_active_config = next;
    s_has_pending_config = false;
    apply = true;
  }
  portEXIT_CRITICAL(&s_config_lock);
  if (apply && s_detector != nullptr) {
    s_detector->cfg = next;
  }
}

void point_cloud_callback(const emotion_radar_point_t *points, size_t point_count,
                          uint16_t frame_id, void *user_ctx)
{
  (void) frame_id;
  (void) user_ctx;
  if (s_slots == nullptr || s_frame_queue == nullptr) {
    return;
  }

  portENTER_CRITICAL(&s_mailbox_lock);
  if (s_free_count == 0) {
    portEXIT_CRITICAL(&s_mailbox_lock);
    note_frame_dropped();
    return;
  }
  const uint8_t slot_index = s_free_slots[--s_free_count];
  portEXIT_CRITICAL(&s_mailbox_lock);

  FrameSlot &slot = s_slots[slot_index];
  size_t count = point_count;
  if (count > emotion_fall::kMaxFramePoints) {
    count = emotion_fall::kMaxFramePoints;
  }
  if (points != nullptr && count > 0) {
    for (size_t i = 0; i < count; ++i) {
      slot.points[i].x = points[i].x;
      slot.points[i].y = points[i].y;
      slot.points[i].z = points[i].z;
      slot.points[i].dop_idx = points[i].dop_idx;
      slot.points[i].cluster_id = points[i].cluster_id;
    }
  }
  slot.count = count;
  slot.timestamp_ms = now_ms();

  const int index = slot_index;
  if (xQueueSend(s_frame_queue, &index, 0) != pdTRUE) {
    release_slot(index);
    note_frame_dropped();
    return;
  }
  if (s_task != nullptr) {
    xTaskNotifyGive(s_task);
  }
}

void log_transition(const emotion_fall::Result &result)
{
  switch (result.transition) {
    case emotion_fall::TRANSITION_CANDIDATE:
      ESP_LOGI(kTag, "fall candidate: lying posture after drop (clusters=%" PRIu32
                     ", points=%" PRIu32 ")",
               result.cluster_count, result.point_count);
      break;
    case emotion_fall::TRANSITION_CANCELLED:
      ESP_LOGI(kTag, "fall candidate cancelled");
      break;
    case emotion_fall::TRANSITION_CONFIRMED:
      if (result.fall_event) {
        ESP_LOGW(kTag, "fall confirmed at x=%.2fm y=%.2fm z=%.2fm",
                 result.fall_x, result.fall_y, result.fall_z);
      } else {
        ESP_LOGW(kTag, "additional fall confirmed while alarm already latched");
      }
      break;
    case emotion_fall::TRANSITION_RECOVERED:
      ESP_LOGI(kTag, "fall alarm cleared: subject upright again");
      break;
    case emotion_fall::TRANSITION_NONE:
    default:
      break;
  }
}

void publish_status(const emotion_fall::Result &result, bool have_frame, uint32_t frame_points,
                    uint64_t frame_time_ms, uint64_t now, bool force)
{
  if (have_frame) {
    if (s_fps_window_start_ms == 0) {
      s_fps_window_start_ms = frame_time_ms;
    }
    s_fps_window_frames++;
    s_last_frame_ms = frame_time_ms;
    s_current_points = frame_points;
    const uint64_t elapsed =
        frame_time_ms > s_fps_window_start_ms ? frame_time_ms - s_fps_window_start_ms : 0;
    if (elapsed >= kFpsWindowMs) {
      s_current_fps = static_cast<float>(s_fps_window_frames) * 1000.0F /
                      static_cast<float>(elapsed);
      s_fps_window_frames = 0;
      s_fps_window_start_ms = frame_time_ms;
    }
  } else if (s_last_frame_ms != 0 && now > s_last_frame_ms &&
             now - s_last_frame_ms > kFrameStaleMs) {
    s_current_fps = 0.0F;
    s_current_points = 0;
    s_fps_window_frames = 0;
    s_fps_window_start_ms = 0;
  }

  emotion_fall_status_t status = {};
  status.alarm = result.alarm;
  status.state = to_public_state(result.state);
  status.fall_event = result.fall_event;
  status.fall_x = result.fall_x;
  status.fall_y = result.fall_y;
  status.fall_z = result.fall_z;
  status.point_count = s_current_points;
  status.frame_rate = s_current_fps;
  status.active_tracks = result.active_tracks;
  status.frames_dropped = read_frames_dropped();

  const bool state_changed = !s_has_published ||
                             status.alarm != s_pub_alarm ||
                             status.state != s_pub_state ||
                             status.fall_event;
  const bool diag_changed = status.point_count != s_pub_points ||
                            std::fabs(status.frame_rate - s_pub_fps) >= 0.05F ||
                            status.frames_dropped != s_pub_dropped;
  const bool diag_due = !s_has_published || now >= s_last_diag_ms + kDiagPeriodMs;
  if (!force && !state_changed && !(diag_due && diag_changed)) {
    return;
  }

  s_has_published = true;
  s_pub_alarm = status.alarm;
  s_pub_state = status.state;
  s_pub_points = status.point_count;
  s_pub_fps = status.frame_rate;
  s_pub_dropped = status.frames_dropped;
  s_last_diag_ms = now;

  portENTER_CRITICAL(&s_status_lock);
  s_status = status;
  portEXIT_CRITICAL(&s_status_lock);

  if (s_notify != nullptr) {
    s_notify(&status, s_notify_ctx);
  }
}

void fall_detect_task(void *)
{
  int index = 0;
  struct SimRun {
    bool active;
    uint64_t start_ms;
    uint64_t next_frame_ms;
    SimPlan plan;
  };
  SimRun sim = {};

  while (true) {
    const TickType_t wait_ticks = pdMS_TO_TICKS(sim.active ? 20 : kIdleTickMs);
    (void) ulTaskNotifyTake(pdTRUE, wait_ticks);
    apply_pending_config();
    const uint64_t now = now_ms();

    bool sim_auto_recover = true;
    if (take_sim_request(&sim_auto_recover)) {
      // Discard queued live frames so the scenario is deterministic.
      while (s_frame_queue != nullptr && xQueueReceive(s_frame_queue, &index, 0) == pdTRUE) {
        release_slot(index);
      }
      const emotion_fall::Config cfg = s_detector->cfg;
      emotion_fall::init(*s_detector, &cfg);
      sim.active = true;
      sim.start_ms = now;
      sim.next_frame_ms = now;
      sim.plan = make_sim_plan(cfg, sim_auto_recover);
      ESP_LOGW(kTag,
               "fall simulation started (stand=%ums drop=%ums lie=%ums rise=%ums recover=%ums total=%ums auto_recover=%d)",
               static_cast<unsigned>(sim.plan.stand_ms), static_cast<unsigned>(sim.plan.drop_ms),
               static_cast<unsigned>(sim.plan.lie_ms), static_cast<unsigned>(sim.plan.rise_ms),
               static_cast<unsigned>(sim.plan.recover_ms), static_cast<unsigned>(sim.plan.total_ms),
               sim_auto_recover ? 1 : 0);
    }

    bool processed = false;
    if (sim.active) {
      // Live radar frames are skipped while the synthetic scenario runs.
      while (s_frame_queue != nullptr && xQueueReceive(s_frame_queue, &index, 0) == pdTRUE) {
        release_slot(index);
      }
      const uint32_t elapsed =
          now >= sim.start_ms ? static_cast<uint32_t>(now - sim.start_ms) : 0U;
      if (elapsed >= sim.plan.total_ms) {
        sim.active = false;
        ESP_LOGW(kTag, "fall simulation finished");
      } else if (now >= sim.next_frame_ms) {
        emotion_fall::Point points[kSimPointCount];
        const size_t count = build_sim_frame(sim.plan, elapsed, points, kSimPointCount);
        const emotion_fall::Result result = emotion_fall::process_frame(*s_detector, points, count, now);
        store_latest_frame(points, count, now, result);
        sim.next_frame_ms = now + kSimFrameMs;
        processed = true;
        log_transition(result);
        publish_status(result, true, static_cast<uint32_t>(count), now, now, false);
      }
    } else {
      while (s_frame_queue != nullptr && xQueueReceive(s_frame_queue, &index, 0) == pdTRUE) {
        const FrameSlot &slot = s_slots[index];
        const emotion_fall::Result result = emotion_fall::process_frame(
            *s_detector, slot.points, slot.count, slot.timestamp_ms);
        const uint32_t points = static_cast<uint32_t>(slot.count);
        const uint64_t frame_time = slot.timestamp_ms;
        store_latest_frame(slot.points, slot.count, slot.timestamp_ms, result);
        release_slot(index);
        processed = true;
        log_transition(result);
        publish_status(result, true, points, frame_time, now_ms(), false);
      }
    }
    if (!processed) {
      const emotion_fall::Result result = emotion_fall::tick(*s_detector, now);
      log_transition(result);
      publish_status(result, false, 0, now, now, false);
    }

    if (take_clear_request()) {
      const uint64_t clear_now = now_ms();
      const emotion_fall::Result result = emotion_fall::clear_alarm(*s_detector, clear_now);
      publish_status(result, false, 0, clear_now, clear_now, true);
    }
  }
}

void cleanup_resources()
{
  if (s_frame_queue != nullptr) {
    vQueueDelete(s_frame_queue);
    s_frame_queue = nullptr;
  }
  if (s_slots != nullptr) {
    heap_caps_free(s_slots);
    s_slots = nullptr;
  }
  if (s_detector != nullptr) {
    heap_caps_free(s_detector);
    s_detector = nullptr;
  }
  if (s_latest_points != nullptr) {
    heap_caps_free(s_latest_points);
    s_latest_points = nullptr;
  }
  s_free_count = 0;
}

}  // namespace

extern "C" {

bool emotion_fall_detect_is_supported(void)
{
  return true;
}

esp_err_t emotion_fall_detect_start(emotion_fall_notify_cb_t notify, void *user_ctx)
{
  if (s_task != nullptr) {
    return ESP_OK;
  }
  s_notify = notify;
  s_notify_ctx = user_ctx;

  s_slots = static_cast<FrameSlot *>(alloc_prefer_psram(sizeof(FrameSlot) * kSlotCount));
  s_detector = static_cast<emotion_fall::Detector *>(
      alloc_prefer_psram(sizeof(emotion_fall::Detector)));
  s_latest_points = static_cast<emotion_fall_point_t *>(
      alloc_prefer_psram(sizeof(emotion_fall_point_t) * emotion_fall::kMaxFramePoints));
  if (s_slots == nullptr || s_detector == nullptr || s_latest_points == nullptr) {
    ESP_LOGE(kTag, "allocation failed (slots=%p detector=%p frame=%p)", s_slots, s_detector,
             s_latest_points);
    cleanup_resources();
    return ESP_ERR_NO_MEM;
  }
  std::memset(s_slots, 0, sizeof(FrameSlot) * kSlotCount);
  emotion_fall::init(*s_detector, nullptr);
  portENTER_CRITICAL(&s_frame_lock);
  s_latest_info = {};
  s_latest_info.state = EMOTION_FALL_STATE_NO_PERSON;
  portEXIT_CRITICAL(&s_frame_lock);
  const emotion_fall::Config defaults = emotion_fall::default_config();
  portENTER_CRITICAL(&s_config_lock);
  s_active_config = defaults;
  s_pending_config = defaults;
  s_has_pending_config = false;
  portEXIT_CRITICAL(&s_config_lock);
  portENTER_CRITICAL(&s_flag_lock);
  s_clear_requested = false;
  s_frames_dropped = 0;
  portEXIT_CRITICAL(&s_flag_lock);
  s_free_count = kSlotCount;
  for (size_t i = 0; i < kSlotCount; ++i) {
    s_free_slots[i] = static_cast<uint8_t>(i);
  }

  s_frame_queue = xQueueCreate(kQueueDepth, sizeof(int));
  if (s_frame_queue == nullptr) {
    ESP_LOGE(kTag, "frame queue allocation failed");
    cleanup_resources();
    return ESP_ERR_NO_MEM;
  }

  const esp_err_t cb_err = emotion_radar_register_point_cloud_callback(point_cloud_callback, nullptr);
  if (cb_err != ESP_OK) {
    ESP_LOGE(kTag, "point-cloud callback registration failed: %s", esp_err_to_name(cb_err));
    cleanup_resources();
    return cb_err;
  }

  portENTER_CRITICAL(&s_status_lock);
  s_status = {};
  s_status.state = EMOTION_FALL_STATE_NO_PERSON;
  portEXIT_CRITICAL(&s_status_lock);

  if (xTaskCreate(fall_detect_task, "radar_fall", kTaskStackSize, nullptr, kTaskPriority,
                  &s_task) != pdPASS) {
    s_task = nullptr;
    (void) emotion_radar_register_point_cloud_callback(nullptr, nullptr);
    ESP_LOGE(kTag, "detector task creation failed");
    cleanup_resources();
    return ESP_ERR_NO_MEM;
  }

  ESP_LOGI(kTag, "point-cloud fall detection started (slots=%u, detector=%u bytes in %s)",
           static_cast<unsigned>(kSlotCount),
           static_cast<unsigned>(sizeof(emotion_fall::Detector)),
           heap_caps_get_free_size(MALLOC_CAP_SPIRAM) > 0 ? "PSRAM/heap" : "internal heap");
  return ESP_OK;
}

void emotion_fall_detect_clear_alarm(void)
{
  request_clear();
  if (s_task != nullptr) {
    xTaskNotifyGive(s_task);
  }
}

esp_err_t emotion_fall_detect_simulate_fall(bool auto_recover)
{
  if (s_task == nullptr) {
    return ESP_ERR_INVALID_STATE;
  }
  portENTER_CRITICAL(&s_sim_lock);
  s_sim_requested = true;
  s_sim_auto_recover = auto_recover;
  portEXIT_CRITICAL(&s_sim_lock);
  xTaskNotifyGive(s_task);
  return ESP_OK;
}

bool emotion_fall_detect_get_status(emotion_fall_status_t *status)
{
  if (status == nullptr) {
    return false;
  }
  if (s_task == nullptr) {
    *status = {};
    status->state = EMOTION_FALL_STATE_NO_PERSON;
    return false;
  }
  portENTER_CRITICAL(&s_status_lock);
  *status = s_status;
  portEXIT_CRITICAL(&s_status_lock);
  return true;
}

bool emotion_fall_detect_get_frame(emotion_fall_point_t *points, size_t max_points,
                                   emotion_fall_frame_info_t *info)
{
  if (info == nullptr) {
    return false;
  }
  if (s_task == nullptr || s_latest_points == nullptr) {
    *info = {};
    info->state = EMOTION_FALL_STATE_NO_PERSON;
    return false;
  }
  portENTER_CRITICAL(&s_frame_lock);
  *info = s_latest_info;
  const size_t copy_count =
      s_latest_info.point_count < max_points ? s_latest_info.point_count : max_points;
  if (points != nullptr && copy_count > 0) {
    std::memcpy(points, s_latest_points, copy_count * sizeof(emotion_fall_point_t));
  }
  portEXIT_CRITICAL(&s_frame_lock);
  emotion_fall_status_t status = {};
  if (emotion_fall_detect_get_status(&status)) {
    info->state = status.state;
    info->alarm = status.alarm;
  }
  return info->seq != 0;
}

bool emotion_fall_detect_get_config(emotion_fall_config_t *config)
{
  if (config == nullptr || s_task == nullptr) {
    return false;
  }
  emotion_fall::Config current;
  portENTER_CRITICAL(&s_config_lock);
  current = s_active_config;
  portEXIT_CRITICAL(&s_config_lock);
  to_c_config(current, config);
  return true;
}

esp_err_t emotion_fall_detect_set_config(const emotion_fall_config_t *config)
{
  if (config == nullptr || !valid_config(*config)) {
    return ESP_ERR_INVALID_ARG;
  }
  if (s_task == nullptr) {
    return ESP_ERR_INVALID_STATE;
  }
  emotion_fall::Config next;
  from_c_config(*config, &next);
  portENTER_CRITICAL(&s_config_lock);
  s_pending_config = next;
  s_has_pending_config = true;
  portEXIT_CRITICAL(&s_config_lock);
  xTaskNotifyGive(s_task);
  return ESP_OK;
}

void emotion_fall_detect_reset_config(void)
{
  if (s_task == nullptr) {
    return;
  }
  const emotion_fall::Config defaults = emotion_fall::default_config();
  portENTER_CRITICAL(&s_config_lock);
  s_pending_config = defaults;
  s_has_pending_config = true;
  portEXIT_CRITICAL(&s_config_lock);
  xTaskNotifyGive(s_task);
}

}  // extern "C"

#else  // !EMOTION_RADAR_ENABLE_SPI_POINT_CLOUD

extern "C" {

bool emotion_fall_detect_is_supported(void)
{
  return false;
}

esp_err_t emotion_fall_detect_start(emotion_fall_notify_cb_t, void *)
{
  return ESP_ERR_NOT_SUPPORTED;
}

void emotion_fall_detect_clear_alarm(void)
{
}

esp_err_t emotion_fall_detect_simulate_fall(bool)
{
  return ESP_ERR_NOT_SUPPORTED;
}

bool emotion_fall_detect_get_status(emotion_fall_status_t *status)
{
  if (status != nullptr) {
    *status = {};
    status->state = EMOTION_FALL_STATE_NO_PERSON;
  }
  return false;
}

bool emotion_fall_detect_get_frame(emotion_fall_point_t *, size_t,
                                   emotion_fall_frame_info_t *info)
{
  if (info != nullptr) {
    *info = {};
    info->state = EMOTION_FALL_STATE_NO_PERSON;
  }
  return false;
}

bool emotion_fall_detect_get_config(emotion_fall_config_t *)
{
  return false;
}

esp_err_t emotion_fall_detect_set_config(const emotion_fall_config_t *)
{
  return ESP_ERR_NOT_SUPPORTED;
}

void emotion_fall_detect_reset_config(void)
{
}

}  // extern "C"

#endif
