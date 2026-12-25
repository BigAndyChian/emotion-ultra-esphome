#pragma once

#include <stdbool.h>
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

/** Copy the latest published status; returns false before the detector is started. */
bool emotion_fall_detect_get_status(emotion_fall_status_t *status);

#ifdef __cplusplus
}
#endif
