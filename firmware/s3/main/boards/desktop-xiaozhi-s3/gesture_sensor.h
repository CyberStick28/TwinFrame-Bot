#pragma once
#include <driver/i2c_master.h>
#include <cJSON.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <functional>

class GestureSensor {
public:
    bool Start(i2c_master_bus_handle_t bus, std::function<void(const char*)> notification);
    cJSON* StatusJson();

private:
    i2c_master_dev_handle_t device_ = nullptr;
    portMUX_TYPE lock_ = portMUX_INITIALIZER_UNLOCKED;
    bool online_ = false;
    int last_ = -1;
    int64_t last_time_ = 0;
    unsigned init_attempts_ = 0;
    unsigned read_errors_ = 0;
    esp_err_t last_error_ = ESP_OK;
    int last_register_ = -1;
    int64_t last_transfer_us_ = 0;
    const char* event_ = "not_started";
    std::function<void(const char*)> notification_;
    esp_err_t Write(uint8_t reg, uint8_t value);
    esp_err_t Read(uint8_t reg, uint8_t* data, size_t length);
    bool Initialize();
    void Run();
};
