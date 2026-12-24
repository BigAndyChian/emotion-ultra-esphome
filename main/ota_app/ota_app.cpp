#include "ota_app.h"

#include <string>
#include <cstring>
#include <cctype>
#include <climits>

#include "esp_log.h"
#include "esp_http_client.h"
#include "esp_crt_bundle.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esphome/core/application.h"
#include "esphome/core/component.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"
#include "esphome/core/version.h"
#include "esphome/components/update/update_entity.h"
#include "esphome/components/text/text.h"
#include "esphome/components/text_sensor/text_sensor.h"
#include "esphome/components/json/json_util.h"
#include "esphome/components/network/util.h"

#include "entity_helpers.h"
#include "url_ota.h"
#include "board_kv.h"
#include "esphome/components/ota/ota_backend.h"

using namespace esphome;

static const char *const TAG = "ota_app";

static const char *DEFAULT_MANIFEST_URL =
    "https://raw.githubusercontent.com/BigAndyChian/emotion-ultra-esphome/main/firmware/manifest.json";

#define OTA_KV_NAMESPACE "dev_sys"
#define OTA_KV_KEY_URL   "ota_url"

#ifdef ESPHOME_PROJECT_VERSION
static const char *const FIRMWARE_VERSION = ESPHOME_PROJECT_VERSION;
#else
static const char *const FIRMWARE_VERSION = "eMotionUltra-2026.10.0";
#endif

namespace {

class FirmwareUpdateEntity;

static FirmwareUpdateEntity *s_firmware_update = nullptr;
static text::Text *s_ota_url_text = nullptr;
static text_sensor::TextSensor *s_ota_current_version_sensor = nullptr;
static text_sensor::TextSensor *s_ota_latest_version_sensor = nullptr;

struct CheckResult {
  update::UpdateInfo info;
  int firmware_size{-1};
  bool valid{false};
  const LogString *error_str{nullptr};
};

class FirmwareUpdateEntity final : public update::UpdateEntity, public PollingComponent {
 public:
  FirmwareUpdateEntity() : PollingComponent(21600000) {}  // Poll check every 6 hours

  void setup() override;
  void update() override;
  void perform(bool force) override;
  void check() override { this->update(); }
  void schedule_source_url_and_check(const std::string &url) {
    this->defer([this, url]() {
      this->set_source_url(url);
      this->check();
    });
  }

  void set_source_url(const std::string &url) { this->source_url_ = url; }
  const std::string &get_source_url() const { return this->source_url_; }

  float get_setup_priority() const override { return setup_priority::AFTER_WIFI; }

  void handle_ota_event(url_ota_event_t event, int written, int total, esp_err_t error);

 protected:
  static void update_task(void *params);
  TaskHandle_t update_task_handle_{nullptr};
  uint8_t initial_check_remaining_{0};
  int firmware_size_{-1};
  std::string source_url_;
};

static void ota_event_callback(url_ota_event_t event, int written, int total, esp_err_t error, void *context) {
  auto *self = static_cast<FirmwareUpdateEntity *>(context);
  if (self != nullptr) {
    self->handle_ota_event(event, written, total, error);
  }
}

void FirmwareUpdateEntity::setup() {
  url_ota_init(ota_event_callback, this);

  this->update_info_.current_version = FIRMWARE_VERSION;
  this->update_info_.title = "ESP32 Emotion Ultra";
  this->state_ = update::UPDATE_STATE_NO_UPDATE;
  this->publish_state();

  // Retry check after boot every 5 seconds until connected (up to 60s)
  this->initial_check_remaining_ = 12;
  this->set_interval("init_ota_chk", 5000, [this]() {
    bool connected = network::is_connected();
    if (--this->initial_check_remaining_ == 0 || connected) {
      this->cancel_interval("init_ota_chk");
      if (connected) {
        this->update();
      }
    }
  });
}

void FirmwareUpdateEntity::handle_ota_event(url_ota_event_t event, int written, int total, esp_err_t error) {
  if (event == URL_OTA_EVENT_WRITE_FLASH) {
    if (written >= 0 && total > 0) {
      float pct = (float) written * 100.0f / (float) total;
      if (pct < 0.0f) pct = 0.0f;
      if (pct > 100.0f) pct = 100.0f;
      // Publish only when progress increments to avoid flooding native API
      if (static_cast<int>(pct) > static_cast<int>(this->update_info_.progress)) {
        this->defer("ota_flash_prog", [this, pct]() {
          this->state_ = update::UPDATE_STATE_INSTALLING;
          this->update_info_.has_progress = true;
          this->update_info_.progress = pct;
          this->publish_state();
        });
      }
    } else if (written > 0 && this->update_info_.has_progress) {
      // Server omitted Content-Length: clear numeric 0% so HA shows indeterminate progress
      this->defer("ota_flash_prog", [this]() {
        if (this->update_info_.has_progress) {
          this->state_ = update::UPDATE_STATE_INSTALLING;
          this->update_info_.has_progress = false;
          this->publish_state();
        }
      });
    }
  } else if (event == URL_OTA_EVENT_FINISH || event == URL_OTA_EVENT_SUCCESS) {
#ifdef USE_OTA_STATE_LISTENER
    ota::get_global_ota_callback()->notify_ota_state(ota::OTA_COMPLETED, 100.0f, 0, nullptr);
#endif
    this->defer("ota_flash_prog", [this]() {
      this->state_ = update::UPDATE_STATE_INSTALLING;
      this->update_info_.has_progress = true;
      this->update_info_.progress = 100.0f;
      this->publish_state();
    });
  } else if (event == URL_OTA_EVENT_FAILED || event == URL_OTA_EVENT_ABORT) {
#ifdef USE_OTA_STATE_LISTENER
    ota::get_global_ota_callback()->notify_ota_state(ota::OTA_ERROR, 0.0f, 0, nullptr);
#endif
    this->defer([this, error]() {
      this->state_ = update::UPDATE_STATE_AVAILABLE;
      this->update_info_.has_progress = false;
      this->status_set_error(LOG_STR("OTA flash failed"));
      this->publish_state();
    });
  }
}

void FirmwareUpdateEntity::perform(bool force) {
  if (this->state_ != update::UPDATE_STATE_AVAILABLE && !force) {
    ESP_LOGW(TAG, "Update perform called but no update available (force=%d)", (int) force);
    return;
  }
  if (this->update_info_.firmware_url.empty()) {
    ESP_LOGW(TAG, "No firmware URL configured for update");
    return;
  }

  ESP_LOGI(TAG, "Starting OTA update from URL: %s", this->update_info_.firmware_url.c_str());
  this->state_ = update::UPDATE_STATE_INSTALLING;
  this->update_info_.has_progress = true;
  this->update_info_.progress = 0.0f;
  this->publish_state();

#ifdef USE_OTA_STATE_LISTENER
  ota::get_global_ota_callback()->notify_ota_state(ota::OTA_STARTED, 0.0f, 0, nullptr);
#endif

  esp_err_t err = url_ota_start_with_size(this->update_info_.firmware_url.c_str(), this->firmware_size_);
  if (err != ESP_OK) {
#ifdef USE_OTA_STATE_LISTENER
    ota::get_global_ota_callback()->notify_ota_state(ota::OTA_ERROR, 0.0f, 0, nullptr);
#endif
    ESP_LOGE(TAG, "Failed to start URL OTA: %s", esp_err_to_name(err));
    this->state_ = update::UPDATE_STATE_AVAILABLE;
    this->update_info_.has_progress = false;
    this->status_set_error(LOG_STR("Failed to start OTA task"));
    this->publish_state();
  }
}

void FirmwareUpdateEntity::update() {
  if (!network::is_connected()) {
    ESP_LOGD(TAG, "Network not connected, skipping update check");
    return;
  }
  this->cancel_interval("init_ota_chk");
  if (this->update_task_handle_ != nullptr) {
    ESP_LOGW(TAG, "Update check already in progress");
    return;
  }
  xTaskCreate(FirmwareUpdateEntity::update_task, "ota_manifest_chk", 8192, (void *) this, 1, &this->update_task_handle_);
}

void FirmwareUpdateEntity::update_task(void *params) {
  auto *self = static_cast<FirmwareUpdateEntity *>(params);
  auto *result = new CheckResult();
  auto *info = &result->info;

  std::string response_data;
  response_data.reserve(2048);

  esp_http_client_config_t http_config = {};
  http_config.url = self->source_url_.c_str();
  http_config.crt_bundle_attach = esp_crt_bundle_attach;
  http_config.timeout_ms = 10000;
  http_config.buffer_size = 2048;
  http_config.buffer_size_tx = 2048;
  http_config.keep_alive_enable = false;
  http_config.disable_auto_redirect = true;
  http_config.user_data = &response_data;
  http_config.event_handler = [](esp_http_client_event_t *evt) -> esp_err_t {
    if (evt->event_id == HTTP_EVENT_ON_DATA) {
      const int sc = esp_http_client_get_status_code(evt->client);
      if (sc == 200 || sc == 206) {
        auto *buf = static_cast<std::string *>(evt->user_data);
        if (buf && evt->data && evt->data_len > 0) {
          buf->append(static_cast<const char *>(evt->data), evt->data_len);
        }
      }
    }
    return ESP_OK;
  };

  ESP_LOGI(TAG, "Fetching manifest from: %s", self->source_url_.c_str());
  esp_http_client_handle_t client = esp_http_client_init(&http_config);
  esp_err_t err = ESP_FAIL;
  int status_code = 0;
  if (client != nullptr) {
    for (int hop = 0; hop < 5; ++hop) {
      response_data.clear();
      err = esp_http_client_perform(client);
      status_code = esp_http_client_get_status_code(client);
      const bool is_redirect = (status_code == 301 || status_code == 302 || status_code == 303 ||
                                status_code == 307 || status_code == 308);
      if (is_redirect &&
          (err == ESP_OK || err == ESP_ERR_HTTP_INCOMPLETE_DATA || err == ESP_ERR_HTTP_CONNECTION_CLOSED)) {
        if (esp_http_client_set_redirection(client) == ESP_OK) {
          ESP_LOGD(TAG, "Following redirect (%d)", status_code);
          continue;
        }
      }
      break;
    }
    esp_http_client_cleanup(client);
  }

  if (err != ESP_OK || (status_code != 200 && status_code != 206)) {
    ESP_LOGE(TAG, "Failed to fetch manifest (err=%d, status=%d)", err, status_code);
    result->error_str = LOG_STR("Failed to fetch manifest");
    goto defer_result;
  }

  {
    bool valid = json::parse_json(response_data, [info, result](JsonObject root) -> bool {
      if (!root["name"].is<const char *>() || !root["version"].is<const char *>() ||
          !root["builds"].is<JsonArray>()) {
        ESP_LOGE(TAG, "Manifest JSON missing required fields (name, version, builds)");
        return false;
      }
      info->title = root["name"].as<std::string>();
      info->latest_version = root["version"].as<std::string>();

      auto builds = root["builds"].as<JsonArray>();
      for (auto build : builds) {
        if (!build["chipFamily"].is<const char *>()) continue;
        const char *chip = build["chipFamily"].as<const char *>();
        if (strcasecmp(chip, ESPHOME_VARIANT) == 0 || strcasecmp(chip, "ESP32-S3") == 0 ||
            strcasecmp(chip, "esp32s3") == 0) {
          if (!build["ota"].is<JsonObject>()) continue;
          JsonObject ota = build["ota"].as<JsonObject>();
          if (!ota["path"].is<const char *>()) continue;

          info->firmware_url = ota["path"].as<std::string>();
          if (ota["md5"].is<const char *>()) {
            info->md5 = ota["md5"].as<std::string>();
          }
          if (ota["size"].is<int64_t>()) {
            int64_t sz = ota["size"].as<int64_t>();
            if (sz > 0 && sz <= INT_MAX) {
              result->firmware_size = static_cast<int>(sz);
            }
          }
          if (ota["summary"].is<const char *>()) {
            info->summary = ota["summary"].as<std::string>();
          }
          if (ota["release_url"].is<const char *>()) {
            info->release_url = ota["release_url"].as<std::string>();
          }
          return true;
        }
      }
      ESP_LOGE(TAG, "No matching build found for chipFamily: %s", ESPHOME_VARIANT);
      return false;
    });

    if (!valid) {
      result->error_str = LOG_STR("Failed to parse manifest JSON");
      goto defer_result;
    }

    // Resolve relative firmware_url
    if (!info->firmware_url.empty() && info->firmware_url.find("http://") == std::string::npos &&
        info->firmware_url.find("https://") == std::string::npos) {
      const char *source = self->source_url_.c_str();
      const size_t source_len = strlen(source);
      size_t prefix_len = 0;
      if (info->firmware_url[0] == '/') {
        const char *host_end = source_len > 8 ? strchr(source + 8, '/') : nullptr;
        prefix_len = host_end != nullptr ? host_end - source : source_len;
      } else {
        const char *dir_end = strrchr(source, '/');
        prefix_len = dir_end != nullptr ? dir_end - source + 1 : 0;
      }
      info->firmware_url.insert(0, source, prefix_len);
    }

    info->current_version = FIRMWARE_VERSION;
    result->valid = true;
  }

defer_result:
  self->defer([self, result]() {
    self->update_task_handle_ = nullptr;
    if (result->error_str != nullptr) {
      self->status_set_error(result->error_str);
      delete result;
      return;
    }

    bool trigger_update_available = false;
    update::UpdateState new_state;
    if (result->info.latest_version.empty() || result->info.latest_version == result->info.current_version) {
      new_state = update::UPDATE_STATE_NO_UPDATE;
      ESP_LOGI(TAG, "Firmware is up to date (version: %s)", result->info.current_version.c_str());
    } else {
      new_state = update::UPDATE_STATE_AVAILABLE;
      ESP_LOGI(TAG, "New firmware available: %s -> %s (URL: %s)",
               result->info.current_version.c_str(), result->info.latest_version.c_str(),
               result->info.firmware_url.c_str());
      if (self->state_ != update::UPDATE_STATE_AVAILABLE) {
        trigger_update_available = true;
      }
    }

    self->update_info_ = std::move(result->info);
    self->firmware_size_ = result->firmware_size;
    self->state_ = new_state;
    delete result;

    self->status_clear_error();
    self->publish_state();

    if (s_ota_current_version_sensor != nullptr) {
      s_ota_current_version_sensor->publish_state(self->update_info_.current_version);
    }
    if (s_ota_latest_version_sensor != nullptr) {
      const std::string &latest = self->update_info_.latest_version;
      s_ota_latest_version_sensor->publish_state(latest.empty() ? "Unknown" : latest);
    }

    if (trigger_update_available) {
      self->get_update_available_trigger()->trigger(self->update_info_);
    }
  });

  vTaskDelete(nullptr);
}

class OtaUrlText : public text::Text {
 public:
  explicit OtaUrlText(FirmwareUpdateEntity *updater) : updater_(updater) {}

 protected:
  void control(const std::string &value) override {
    std::string new_url = value;
    while (!new_url.empty() && isspace((unsigned char) new_url.front())) new_url.erase(0, 1);
    while (!new_url.empty() && isspace((unsigned char) new_url.back())) new_url.pop_back();

    if (new_url.empty()) {
      new_url = DEFAULT_MANIFEST_URL;
      board_kv_delete(OTA_KV_NAMESPACE, OTA_KV_KEY_URL);
      ESP_LOGI(TAG, "Reset manifest URL to default: %s", new_url.c_str());
    } else {
      board_kv_set(OTA_KV_NAMESPACE, OTA_KV_KEY_URL, new_url.c_str(), new_url.length() + 1);
      ESP_LOGI(TAG, "Persisted custom manifest URL: %s", new_url.c_str());
    }

    this->publish_state(new_url);
    this->updater_->schedule_source_url_and_check(new_url);
  }

 private:
  FirmwareUpdateEntity *updater_;
};

}  // namespace

extern "C" void ota_app_init(void) {
  if (s_firmware_update != nullptr) {
    return;
  }

  char saved_url[256] = {0};
  size_t saved_len = sizeof(saved_url);
  std::string manifest_url = DEFAULT_MANIFEST_URL;
  if (board_kv_get(OTA_KV_NAMESPACE, OTA_KV_KEY_URL, saved_url, &saved_len) && saved_len > 1 && saved_url[0] != '\0') {
    manifest_url = saved_url;
    ESP_LOGI(TAG, "Loaded persisted manifest URL: %s", manifest_url.c_str());
  } else {
    ESP_LOGI(TAG, "Using default GitHub manifest URL: %s", manifest_url.c_str());
  }

  s_firmware_update = new FirmwareUpdateEntity();
  s_firmware_update->set_source_url(manifest_url);
  EntityHelper::configure(s_firmware_update, "Firmware Update", "firmware_update");
  EntityHelper::set_disabled_by_default(s_firmware_update, false);
  EntityHelper::set_device_class(s_firmware_update, "firmware");
  EntityHelper::set_entity_category(s_firmware_update, ::ENTITY_CATEGORY_CONFIG);
  EntityHelper::set_icon(s_firmware_update, "mdi:cellphone-arrow-down");
  App.register_update(s_firmware_update);
  AppHelper::register_component(s_firmware_update);
  EntityHelper::setup_callbacks(s_firmware_update);

  s_ota_url_text = new OtaUrlText(s_firmware_update);
  EntityHelper::configure(s_ota_url_text, "OTA Manifest URL", "ota_manifest_url");
  EntityHelper::set_disabled_by_default(s_ota_url_text, false);
  s_ota_url_text->traits.set_min_length(0);
  s_ota_url_text->traits.set_max_length(255);
  s_ota_url_text->traits.set_mode(text::TEXT_MODE_TEXT);
  EntityHelper::set_entity_category(s_ota_url_text, ::ENTITY_CATEGORY_CONFIG);
  EntityHelper::set_icon(s_ota_url_text, "mdi:link-variant");
  App.register_text(s_ota_url_text);
  EntityHelper::setup_callbacks(s_ota_url_text);
  s_ota_url_text->publish_state(manifest_url);

  s_ota_current_version_sensor = new text_sensor::TextSensor();
  EntityHelper::configure(s_ota_current_version_sensor, "Current Firmware Version", "current_firmware_version");
  EntityHelper::set_disabled_by_default(s_ota_current_version_sensor, false);
  EntityHelper::set_entity_category(s_ota_current_version_sensor, ::ENTITY_CATEGORY_DIAGNOSTIC);
  EntityHelper::set_icon(s_ota_current_version_sensor, "mdi:chip");
  App.register_text_sensor(s_ota_current_version_sensor);
  EntityHelper::setup_callbacks(s_ota_current_version_sensor);
  s_ota_current_version_sensor->publish_state(FIRMWARE_VERSION);

  s_ota_latest_version_sensor = new text_sensor::TextSensor();
  EntityHelper::configure(s_ota_latest_version_sensor, "Latest Firmware Version", "latest_firmware_version");
  EntityHelper::set_disabled_by_default(s_ota_latest_version_sensor, false);
  EntityHelper::set_entity_category(s_ota_latest_version_sensor, ::ENTITY_CATEGORY_DIAGNOSTIC);
  EntityHelper::set_icon(s_ota_latest_version_sensor, "mdi:tag-arrow-up-outline");
  App.register_text_sensor(s_ota_latest_version_sensor);
  EntityHelper::setup_callbacks(s_ota_latest_version_sensor);
  s_ota_latest_version_sensor->publish_state("Unknown");

  ESP_LOGI(TAG, "OTA update entities registered successfully");
}

