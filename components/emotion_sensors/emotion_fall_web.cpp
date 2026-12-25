#include "emotion_fall_web.h"

#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "emotion_fall_detect.h"
#include "esp_log.h"
#include "esphome/components/web_server_base/web_server_base.h"
#include "esphome/components/web_server_idf/web_server_idf.h"

using namespace esphome;
using namespace esphome::web_server_idf;

namespace {

constexpr char kTag[] = "emotion_fall_web";

bool parse_u32(const std::string &token, uint32_t *out)
{
    if (token.empty() || out == nullptr) {
        return false;
    }
    for (char ch : token) {
        if (ch < '0' || ch > '9') {
            return false;
        }
    }
    errno = 0;
    char *end = nullptr;
    const unsigned long value = std::strtoul(token.c_str(), &end, 10);
    if (end == token.c_str() || *end != '\0' || errno == ERANGE ||
        value > 0xFFFFFFFFUL) {
        return false;
    }
    *out = static_cast<uint32_t>(value);
    return true;
}

bool parse_float(const std::string &token, float *out)
{
    if (token.empty() || out == nullptr) {
        return false;
    }
    errno = 0;
    char *end = nullptr;
    const float value = std::strtof(token.c_str(), &end);
    if (end == token.c_str() || *end != '\0' || errno == ERANGE ||
        !std::isfinite(value)) {
        return false;
    }
    *out = value;
    return true;
}

void append_config_json(std::string &j, const emotion_fall_config_t &c)
{
    char buf[768];
    const int n = snprintf(
        buf, sizeof(buf),
        "{"
        "\"drop_window_ms\":%u,"
        "\"confirm_hold_ms\":%u,"
        "\"settle_window_ms\":%u,"
        "\"recover_hold_ms\":%u,"
        "\"track_timeout_ms\":%u,"
        "\"candidate_gap_ms\":%u,"
        "\"track_reset_gap_ms\":%u,"
        "\"history_interval_ms\":%u,"
        "\"min_upright_span_m\":%.4f,"
        "\"max_lying_span_m\":%.4f,"
        "\"max_span_ratio\":%.4f,"
        "\"min_drop_m\":%.4f,"
        "\"settle_disp_m\":%.4f,"
        "\"recover_rise_m\":%.4f,"
        "\"assoc_gate_m\":%.4f,"
        "\"min_points\":%u"
        "}",
        static_cast<unsigned>(c.drop_window_ms),
        static_cast<unsigned>(c.confirm_hold_ms),
        static_cast<unsigned>(c.settle_window_ms),
        static_cast<unsigned>(c.recover_hold_ms),
        static_cast<unsigned>(c.track_timeout_ms),
        static_cast<unsigned>(c.candidate_gap_ms),
        static_cast<unsigned>(c.track_reset_gap_ms),
        static_cast<unsigned>(c.history_interval_ms),
        static_cast<double>(c.min_upright_span_m),
        static_cast<double>(c.max_lying_span_m),
        static_cast<double>(c.max_span_ratio),
        static_cast<double>(c.min_drop_m),
        static_cast<double>(c.settle_disp_m),
        static_cast<double>(c.recover_rise_m),
        static_cast<double>(c.assoc_gate_m),
        static_cast<unsigned>(c.min_points));
    if (n > 0) {
        j.append(buf, static_cast<size_t>(n < static_cast<int>(sizeof(buf)) ? n
                                                                             : sizeof(buf) - 1));
    }
}

std::string build_config_response(const emotion_fall_config_t &cfg)
{
    std::string j;
    j.reserve(640);
    j += "{\"ok\":true,\"config\":";
    append_config_json(j, cfg);
    j += "}";
    return j;
}

bool apply_config_args(AsyncWebServerRequest *request, emotion_fall_config_t *cfg)
{
    bool ok = true;
    uint32_t u = 0;
    float f = 0.0F;

#define FALL_WEB_ARG_U(field)                                                   \
    do {                                                                        \
        if (request->hasArg(#field)) {                                          \
            if (!parse_u32(request->arg(#field), &u)) {                         \
                ok = false;                                                     \
            } else {                                                            \
                cfg->field = u;                                                 \
            }                                                                   \
        }                                                                       \
    } while (0)

#define FALL_WEB_ARG_F(field)                                                   \
    do {                                                                        \
        if (request->hasArg(#field)) {                                          \
            if (!parse_float(request->arg(#field), &f)) {                       \
                ok = false;                                                     \
            } else {                                                            \
                cfg->field = f;                                                 \
            }                                                                   \
        }                                                                       \
    } while (0)

    FALL_WEB_ARG_U(drop_window_ms);
    FALL_WEB_ARG_U(confirm_hold_ms);
    FALL_WEB_ARG_U(settle_window_ms);
    FALL_WEB_ARG_U(recover_hold_ms);
    FALL_WEB_ARG_U(track_timeout_ms);
    FALL_WEB_ARG_U(candidate_gap_ms);
    FALL_WEB_ARG_U(track_reset_gap_ms);
    FALL_WEB_ARG_U(history_interval_ms);
    FALL_WEB_ARG_U(min_points);
    FALL_WEB_ARG_F(min_upright_span_m);
    FALL_WEB_ARG_F(max_lying_span_m);
    FALL_WEB_ARG_F(max_span_ratio);
    FALL_WEB_ARG_F(min_drop_m);
    FALL_WEB_ARG_F(settle_disp_m);
    FALL_WEB_ARG_F(recover_rise_m);
    FALL_WEB_ARG_F(assoc_gate_m);

#undef FALL_WEB_ARG_U
#undef FALL_WEB_ARG_F
    return ok;
}

std::string build_pointcloud_json()
{
    emotion_fall_frame_info_t info = {};
    std::vector<emotion_fall_point_t> points(EMOTION_FALL_MAX_FRAME_POINTS);
    (void)emotion_fall_detect_get_frame(points.data(), points.size(), &info);

    emotion_fall_status_t status = {};
    (void)emotion_fall_detect_get_status(&status);
    const float fps = status.frame_rate;

    std::string j;
    j.reserve(4096);
    char buf[192];
    snprintf(buf, sizeof(buf),
             "{\"ok\":true,\"seq\":%u,\"ts_ms\":%llu,\"count\":%u,"
             "\"tracks\":%u,\"state\":%u,\"alarm\":%s,\"fps\":%.2f,"
             "\"max\":%u,\"points\":[",
             static_cast<unsigned>(info.seq),
             static_cast<unsigned long long>(info.timestamp_ms),
             static_cast<unsigned>(info.point_count),
             static_cast<unsigned>(info.active_tracks),
             static_cast<unsigned>(info.state), info.alarm ? "true" : "false",
             static_cast<double>(fps),
             static_cast<unsigned>(EMOTION_FALL_MAX_FRAME_POINTS));
    j += buf;

    const size_t count = info.point_count < points.size() ? info.point_count
                                                          : points.size();
    for (size_t i = 0; i < count; ++i) {
        const emotion_fall_point_t &p = points[i];
        if (i > 0) {
            j += ",";
        }
        snprintf(buf, sizeof(buf), "[%.3f,%.3f,%.3f,%d,%d]",
                 static_cast<double>(p.x), static_cast<double>(p.y),
                 static_cast<double>(p.z), static_cast<int>(p.dop_idx),
                 static_cast<int>(p.cluster_id));
        j += buf;
    }
    j += "]}";
    return j;
}

class FallWebHandler final : public AsyncWebHandler {
 public:
    bool canHandle(AsyncWebServerRequest *request) const override
    {
        char url_buf[AsyncWebServerRequest::URL_BUF_SIZE];
        const StringRef url = request->url_to(url_buf);
        return url == "/pointcloud" || url == "/fall/config" || url == "/fall/clear" ||
               url == "/fall/simulate";
    }

    void handleRequest(AsyncWebServerRequest *request) override
    {
        char url_buf[AsyncWebServerRequest::URL_BUF_SIZE];
        const StringRef url = request->url_to(url_buf);

        if (url == "/pointcloud") {
            if (request->method() != HTTP_GET) {
                request->send(405, "text/plain", "Method Not Allowed");
                return;
            }
            if (!emotion_fall_detect_is_supported()) {
                request->send(503, "application/json",
                              "{\"ok\":false,\"error\":\"point cloud disabled\"}");
                return;
            }
            const std::string json = build_pointcloud_json();
            request->send(200, "application/json", json.c_str());
            return;
        }

        if (url == "/fall/config") {
            if (request->method() == HTTP_GET) {
                emotion_fall_config_t cfg = {};
                if (!emotion_fall_detect_get_config(&cfg)) {
                    request->send(503, "application/json",
                                  "{\"ok\":false,\"error\":\"detector not running\"}");
                    return;
                }
                const std::string json = build_config_response(cfg);
                request->send(200, "application/json", json.c_str());
                return;
            }
            if (request->method() == HTTP_POST) {
                emotion_fall_config_t cfg = {};
                if (!emotion_fall_detect_get_config(&cfg)) {
                    request->send(503, "application/json",
                                  "{\"ok\":false,\"error\":\"detector not running\"}");
                    return;
                }
                if (request->hasArg("reset")) {
                    const std::string reset = request->arg("reset");
                    if (reset == "1" || reset == "true") {
                        emotion_fall_detect_reset_config();
                        request->send(200, "application/json",
                                      "{\"ok\":true,\"reset\":true}");
                        return;
                    }
                }
                if (!apply_config_args(request, &cfg)) {
                    request->send(400, "application/json",
                                  "{\"ok\":false,\"error\":\"invalid value\"}");
                    return;
                }
                const esp_err_t err = emotion_fall_detect_set_config(&cfg);
                if (err != ESP_OK) {
                    char err_json[128];
                    snprintf(err_json, sizeof(err_json),
                             "{\"ok\":false,\"error\":\"%s\"}", esp_err_to_name(err));
                    request->send(err == ESP_ERR_INVALID_ARG ? 400 : 503,
                                  "application/json", err_json);
                    return;
                }
                const std::string json = build_config_response(cfg);
                request->send(200, "application/json", json.c_str());
                return;
            }
            request->send(405, "text/plain", "Method Not Allowed");
            return;
        }

        if (url == "/fall/clear") {
            if (request->method() != HTTP_POST) {
                request->send(405, "text/plain", "Method Not Allowed");
                return;
            }
            if (!emotion_fall_detect_is_supported()) {
                request->send(503, "application/json",
                              "{\"ok\":false,\"error\":\"fall detection disabled\"}");
                return;
            }
            emotion_fall_detect_clear_alarm();
            request->send(200, "application/json", "{\"ok\":true}");
            return;
        }

        if (url == "/fall/simulate") {
            if (request->method() != HTTP_POST) {
                request->send(405, "text/plain", "Method Not Allowed");
                return;
            }
            if (!emotion_fall_detect_is_supported()) {
                request->send(503, "application/json",
                              "{\"ok\":false,\"error\":\"fall detection disabled\"}");
                return;
            }
            bool auto_recover = true;
            if (request->hasArg("recover")) {
                const std::string recover = request->arg("recover");
                auto_recover = !(recover == "0" || recover == "false");
            }
            const esp_err_t err = emotion_fall_detect_simulate_fall(auto_recover);
            if (err != ESP_OK) {
                char err_json[128];
                snprintf(err_json, sizeof(err_json),
                         "{\"ok\":false,\"error\":\"%s\"}", esp_err_to_name(err));
                request->send(err == ESP_ERR_INVALID_STATE ? 503 : 500,
                              "application/json", err_json);
                return;
            }
            request->send(200, "application/json",
                          auto_recover
                              ? "{\"ok\":true,\"simulate\":true,\"auto_recover\":true}"
                              : "{\"ok\":true,\"simulate\":true,\"auto_recover\":false}");
            return;
        }

        request->send(404, "text/plain", "Not Found");
    }
};

bool s_registered = false;

}  // namespace

extern "C" void emotion_fall_web_init(void)
{
    if (s_registered) {
        return;
    }
    if (!emotion_fall_detect_is_supported()) {
        return;
    }
    if (esphome::web_server_base::global_web_server_base == nullptr) {
        ESP_LOGW(kTag, "global_web_server_base is null; /pointcloud and /fall endpoints not registered");
        return;
    }
    esphome::web_server_base::global_web_server_base->add_handler(new FallWebHandler());
    s_registered = true;
    ESP_LOGI(kTag, "Registered /pointcloud and /fall endpoints");
}
