#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <esp_err.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    EMOTION_FALL_STATE_NO_PERSON = 0,
    EMOTION_FALL_STATE_MONITORING = 1,
    EMOTION_FALL_STATE_CANDIDATE = 2,
    EMOTION_FALL_STATE_CONFIRMED = 3,
} emotion_fall_state_t;

typedef struct {
    bool alarm;                 /* latched fall alarm */
    emotion_fall_state_t state; /* composite state used by the text sensor */
    bool fall_event;            /* true once when a new fall is confirmed */
    float fall_x;               /* confirmed fall location (m), 0 when no alarm */
    float fall_y;
    float fall_z;
    uint32_t point_count;       /* points in the latest 0x0A08 frame */
    float frame_rate;           /* measured point-cloud frame rate (fps) */
    uint8_t active_tracks;      /* tracked clusters in the latest frame */
    uint32_t frames_dropped;    /* frames overwritten before processing */
} emotion_fall_status_t;

typedef void (*emotion_fall_notify_cb_t)(const emotion_fall_status_t *status, void *user_ctx);

/** Maximum points stored per point-cloud frame snapshot. */
#define EMOTION_FALL_MAX_FRAME_POINTS 128

/** One 0x0A08 point (same 20-byte layout as the radar wire point). */
typedef struct {
    float x;
    float y;
    float z;
    int32_t dop_idx;
    int32_t cluster_id;
} emotion_fall_point_t;

/** Metadata for the latest processed point-cloud frame. */
typedef struct {
    uint32_t seq;            /* incremented for every processed frame (0 = none yet) */
    uint64_t timestamp_ms;   /* detector clock (esp_timer ms) of the frame */
    uint32_t point_count;    /* points in that frame */
    uint8_t active_tracks;   /* active tracks in that frame */
    bool alarm;              /* current latched alarm */
    emotion_fall_state_t state; /* current composite state */
} emotion_fall_frame_info_t;

/** Runtime-tunable detector thresholds (mirrors emotion_fall::Config). */
typedef struct {
    uint32_t drop_window_ms;
    uint32_t confirm_hold_ms;
    uint32_t settle_window_ms;
    uint32_t recover_hold_ms;
    uint32_t track_timeout_ms;
    uint32_t candidate_gap_ms;
    uint32_t track_reset_gap_ms;
    uint32_t history_interval_ms;
    float min_upright_span_m;
    float max_lying_span_m;
    float max_span_ratio;
    float min_drop_m;
    float settle_disp_m;
    float recover_rise_m;
    float assoc_gate_m;
    uint32_t min_points;
} emotion_fall_config_t;

/** True when the build enables the SPI point-cloud receiver and the detector. */
bool emotion_fall_detect_is_supported(void);

/**
 * Start the point-cloud fall detector.
 *
 * Registers the (lightweight) 0x0A08 point-cloud callback, which only copies
 * each frame into a small preallocated slot and wakes a low-priority task.
 * All clustering, tracking and the fall state machine run in that task.
 * Call before emotion_radar_start(). Returns ESP_ERR_NOT_SUPPORTED when the
 * build disables CONFIG_EMOTION_RADAR_SPI_POINT_CLOUD.
 */
esp_err_t emotion_fall_detect_start(emotion_fall_notify_cb_t notify, void *user_ctx);

/** Request clearing the latched fall alarm (processed by the detector task). */
void emotion_fall_detect_clear_alarm(void);

/**
 * Run a synthetic fall scenario through the real detector (no physical fall needed):
 * standing -> drop -> lying still -> optional stand-up recovery.
 *
 * While active (~8 s with default thresholds) synthetic 0x0A08 frames replace the
 * live radar frames, drive the normal state machine / events / notifications and
 * update the /pointcloud snapshot so the PC tool can visualise the demo.  With
 * auto_recover=true the alarm clears by itself once the synthetic subject stands up
 * again for recover_hold_ms; with false it stays latched until clear_alarm().
 * Returns ESP_ERR_INVALID_STATE before the detector has started and
 * ESP_ERR_NOT_SUPPORTED when the point-cloud build is disabled.
 */
esp_err_t emotion_fall_detect_simulate_fall(bool auto_recover);

/** Copy the latest published status; returns false before the detector is started. */
bool emotion_fall_detect_get_status(emotion_fall_status_t *status);

/**
 * Copy the latest processed point-cloud frame.
 *
 * Copies up to max_points points into `points`; info->point_count reports the
 * full point count of the stored frame.  Returns false when no frame has been
 * processed yet (or the detector is not running).
 */
bool emotion_fall_detect_get_frame(emotion_fall_point_t *points, size_t max_points,
                                   emotion_fall_frame_info_t *info);

/** Read the active detector thresholds; returns false before the detector starts. */
bool emotion_fall_detect_get_config(emotion_fall_config_t *config);

/**
 * Queue new detector thresholds.  The detector task applies them before
 * processing the next frame; existing tracks/alarm are kept.  Returns
 * ESP_ERR_INVALID_ARG for out-of-range values and ESP_ERR_INVALID_STATE when
 * the detector is not running.
 */
esp_err_t emotion_fall_detect_set_config(const emotion_fall_config_t *config);

/** Queue restoring the compiled-in default thresholds. */
void emotion_fall_detect_reset_config(void);

#ifdef __cplusplus
}
#endif
