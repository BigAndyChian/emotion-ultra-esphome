#pragma once

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Register the fall-detection / point-cloud web endpoints on ESPHome's active
 * web server:
 *   GET  /pointcloud   latest raw 0x0A08 point-cloud frame (JSON)
 *   GET  /fall/config  current runtime tunables (JSON)
 *   POST /fall/config  update runtime tunables (form-urlencoded)
 *   POST /fall/clear   clear a latched fall alarm
 *
 * Safe to call more than once; it is a no-op when the web server is not
 * active or the point-cloud receiver is disabled in the build.
 */
void emotion_fall_web_init(void);

#ifdef __cplusplus
}
#endif
