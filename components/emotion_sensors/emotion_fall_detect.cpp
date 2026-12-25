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
constexpr uint64_t kStatsLogPeriodMs = 5000;
constexpr uint64_t kFpsWindowMs = 1000;
constexpr uint64_t kFrameStaleMs = 2000;

static_assert(emotion_fall::kMaxFramePoints >= 128,
              "fall detector frame slots must hold the 0x0A08 payload maximum");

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

// Task-local diagnostics / publish bookkeeping (only touched by the detector task).
bool s_has_published = false;
emotion_fall_state_t s_pub_state = EMOTION_FALL_STATE_NO_PERSON;
bool s_pub_alarm = false;
uint32_t s_pub_points = 0;
float s_pub_fps = 0.0F;
uint32_t s_pub_dropped = 0;
uint64_t s_last_diag_ms = 0;
uint64_t s_last_stats_log_ms = 0;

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

  if (now >= s_last_stats_log_ms + kStatsLogPeriodMs) {
    s_last_stats_log_ms = now;
    ESP_LOGI(kTag,
             "diag: state=%d alarm=%d points=%" PRIu32 " fps=%.1f tracks=%" PRIu32
             " dropped=%" PRIu32,
             static_cast<int>(status.state), status.alarm ? 1 : 0, status.point_count,
             status.frame_rate, status.active_tracks, status.frames_dropped);
  }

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
  while (true) {
    (void) ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(kIdleTickMs));
    const uint64_t now = now_ms();

    bool processed = false;
    while (s_frame_queue != nullptr && xQueueReceive(s_frame_queue, &index, 0) == pdTRUE) {
      const FrameSlot &slot = s_slots[index];
      const emotion_fall::Result result = emotion_fall::process_frame(
          *s_detector, slot.points, slot.count, slot.timestamp_ms);
      const uint32_t points = static_cast<uint32_t>(slot.count);
      const uint64_t frame_time = slot.timestamp_ms;
      release_slot(index);
      processed = true;
      log_transition(result);
      publish_status(result, true, points, frame_time, now_ms(), false);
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
  if (s_slots == nullptr || s_detector == nullptr) {
    ESP_LOGE(kTag, "allocation failed (slots=%p detector=%p)", s_slots, s_detector);
    cleanup_resources();
    return ESP_ERR_NO_MEM;
  }
  std::memset(s_slots, 0, sizeof(FrameSlot) * kSlotCount);
  emotion_fall::init(*s_detector, nullptr);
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

bool emotion_fall_detect_get_status(emotion_fall_status_t *status)
{
  if (status != nullptr) {
    *status = {};
    status->state = EMOTION_FALL_STATE_NO_PERSON;
  }
  return false;
}

}  // extern "C"

#endif
