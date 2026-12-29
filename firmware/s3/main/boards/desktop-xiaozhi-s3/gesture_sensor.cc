#include "gesture_sensor.h"
#include <esp_log.h>
#include <esp_timer.h>

namespace seeed_paj7620 {
// Unmodified register table and definitions, MIT licensed; see third_party/LICENSE.
#include "third_party/paj7620.h"
}  // namespace seeed_paj7620
namespace {
constexpr char kTag[] = "Paj7620";
constexpr const char* kNames[] = {"up",   "down",      "left",          "right", "push",
                                  "pull", "clockwise", "anticlockwise", "wave"};
constexpr const char* kLabels[] = {"手势：上",     "手势：下",     "手势：左",
                                   "手势：右",     "手势：靠近",   "手势：远离",
                                   "手势：顺时针", "手势：逆时针", "手势：挥手"};
}  // namespace

esp_err_t GestureSensor::Write(uint8_t reg, uint8_t value) {
    const uint8_t data[] = {reg, value};
    const int64_t start = esp_timer_get_time();
    // A 128x64 OLED frame takes about 93 ms on this shared 100 kHz bus.
    const esp_err_t err = i2c_master_transmit(device_, data, sizeof(data), 250);
    portENTER_CRITICAL(&lock_);
    last_error_ = err;
    last_register_ = reg;
    last_transfer_us_ = esp_timer_get_time() - start;
    portEXIT_CRITICAL(&lock_);
    return err;
}
esp_err_t GestureSensor::Read(uint8_t reg, uint8_t* data, size_t length) {
    const int64_t start = esp_timer_get_time();
    const esp_err_t err = i2c_master_transmit_receive(device_, &reg, 1, data, length, 250);
    portENTER_CRITICAL(&lock_);
    last_error_ = err;
    last_register_ = reg;
    last_transfer_us_ = esp_timer_get_time() - start;
    portEXIT_CRITICAL(&lock_);
    return err;
}

bool GestureSensor::Start(i2c_master_bus_handle_t bus,
                          std::function<void(const char*)> notification) {
    if (!bus) {
        ESP_LOGW(kTag, "Shared bus unavailable; gesture disabled");
        return false;
    }
    i2c_device_config_t config = {};
    config.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    config.device_address = PAJ7620_I2C_ADDR;
    config.scl_speed_hz = 100000;
    if (i2c_master_bus_add_device(bus, &config, &device_) != ESP_OK)
        return false;
    notification_ = std::move(notification);
    portENTER_CRITICAL(&lock_);
    event_ = "initializing";
    portEXIT_CRITICAL(&lock_);
    if (xTaskCreate([](void* p) { static_cast<GestureSensor*>(p)->Run(); }, "gesture", 3072, this,
                    2, nullptr) != pdPASS) {
        portENTER_CRITICAL(&lock_);
        event_ = "task_unavailable";
        portEXIT_CRITICAL(&lock_);
        i2c_master_bus_rm_device(device_);
        device_ = nullptr;
        ESP_LOGE(kTag, "Cannot create gesture worker; audio/network stay enabled");
        return false;
    }
    return true;
}

bool GestureSensor::Initialize() {
    vTaskDelay(pdMS_TO_TICKS(10));
    uint8_t id[2] = {};
    if (Write(PAJ7620_REG_BANK_SEL, 0) != ESP_OK)
        return false;
    vTaskDelay(pdMS_TO_TICKS(50));
    const esp_err_t id_error = Read(0, id, sizeof(id));
    if (id_error != ESP_OK || id[0] != 0x20 || id[1] != 0x76) {
        ESP_LOGW(kTag, "ID read at 0x73: %s bytes=%02x %02x", esp_err_to_name(id_error), id[0],
                 id[1]);
        return false;
    }
    for (const auto& item : seeed_paj7620::initRegisterArray) {
        if (Write(item[0], item[1]) != ESP_OK)
            return false;
    }
    // Seeed NEAR_120FPS report mode, using the already-created shared I2C bus.
    if (Write(PAJ7620_REG_BANK_SEL, 1) != ESP_OK || Write(0x65, 148) != ESP_OK ||
        Write(PAJ7620_REG_BANK_SEL, 0) != ESP_OK)
        return false;
    return true;
}

void GestureSensor::Run() {
    unsigned errors = 0;
    bool announced_offline = false;
    while (true) {
        portENTER_CRITICAL(&lock_);
        const bool online = online_;
        if (!online)
            ++init_attempts_;
        const unsigned attempt = init_attempts_;
        portEXIT_CRITICAL(&lock_);
        if (!online) {
            if (!Initialize()) {
                portENTER_CRITICAL(&lock_);
                event_ = "initialization_failed_retrying";
                portEXIT_CRITICAL(&lock_);
                if (attempt == 1 || attempt % 30 == 0)
                    ESP_LOGW(kTag, "0x73 init failed, attempt=%u; retry in 2s", attempt);
                if (!announced_offline && notification_)
                    notification_("手势模块未连接");
                announced_offline = true;
                vTaskDelay(pdMS_TO_TICKS(2000));
                continue;
            }
            portENTER_CRITICAL(&lock_);
            online_ = true;
            event_ = "online";
            portEXIT_CRITICAL(&lock_);
            errors = 0;
            announced_offline = false;
            ESP_LOGI(kTag, "PAJ7620U2 ID=7620 address=0x73 online after %u attempts", attempt);
            if (notification_)
                notification_("手势已连接");
        }
        uint8_t hi = 0, lo = 0;
        const bool ok = Read(PAJ7620_REG_RESULT_H, &hi, 1) == ESP_OK &&
                        Read(PAJ7620_REG_RESULT_L, &lo, 1) == ESP_OK;
        if (!ok) {
            ++errors;
            portENTER_CRITICAL(&lock_);
            ++read_errors_;
            if (errors >= 3) {
                online_ = false;
                event_ = "read_failed_retrying";
            }
            portEXIT_CRITICAL(&lock_);
            if (errors == 3)
                ESP_LOGW(kTag, "Three read failures: %s reg=0x%02x transfer=%lldus; reinitialize",
                         esp_err_to_name(last_error_), last_register_, last_transfer_us_);
        } else {
            errors = 0;
            const uint16_t code = (uint16_t(hi) << 8) | lo;
            const int64_t now = esp_timer_get_time();
            int gesture = -1;
            for (int i = 0; i < 9; ++i)
                if (code == (1U << i))
                    gesture = i;
            bool notify = false;
            portENTER_CRITICAL(&lock_);
            online_ = true;
            if (gesture >= 0 && (gesture != last_ || now - last_time_ >= 500000)) {
                last_ = gesture;
                last_time_ = now;
                notify = true;
                event_ = "gesture_received";
            }
            portEXIT_CRITICAL(&lock_);
            if (notify) {
                ESP_LOGI(kTag, "Gesture %s code=0x%04x", kNames[gesture], code);
                if (notification_)
                    notification_(kLabels[gesture]);
            }
        }
        vTaskDelay(pdMS_TO_TICKS(errors >= 3 ? 1000 : 50));
    }
}

cJSON* GestureSensor::StatusJson() {
    portENTER_CRITICAL(&lock_);
    const bool online = online_;
    const int last = last_;
    const int64_t time = last_time_;
    const unsigned attempts = init_attempts_, errors = read_errors_;
    const char* event = event_;
    const esp_err_t error = last_error_;
    const int reg = last_register_;
    const int64_t transfer = last_transfer_us_;
    portEXIT_CRITICAL(&lock_);
    cJSON* json = cJSON_CreateObject();
    if (!json)
        return nullptr;
    cJSON_AddStringToObject(json, "model", "PAJ7620U2");
    cJSON_AddBoolToObject(json, "online", online);
    cJSON_AddNumberToObject(json, "init_attempts", attempts);
    cJSON_AddNumberToObject(json, "read_errors", errors);
    cJSON_AddStringToObject(json, "event", event);
    cJSON_AddStringToObject(json, "last_i2c_error", esp_err_to_name(error));
    cJSON_AddNumberToObject(json, "last_register", reg);
    cJSON_AddNumberToObject(json, "last_transfer_us", transfer);
    cJSON_AddStringToObject(json, "last_gesture", last < 0 ? "none" : kNames[last]);
    cJSON_AddNumberToObject(json, "age_ms", time ? (esp_timer_get_time() - time) / 1000 : -1);
    return json;
}
