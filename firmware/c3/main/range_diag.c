#include "range_diag.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/usb_serial_jtag.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "guard_service.h"
#include "vl53l0x.h"
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define FRONT_XSHUT GPIO_NUM_0
#define REAR_XSHUT GPIO_NUM_1
#define DEFAULT_ADDR 0x29
#define FRONT_ADDR 0x30
#define REAR_ADDR 0x31
#define XSHUT_MASK ((1ULL << FRONT_XSHUT) | (1ULL << REAR_XSHUT))
#define EXISTING_MASK                                                          \
  ((0xFULL << 5) | (1ULL << 9) | (1ULL << 10) | (1ULL << 20) | (1ULL << 21))
_Static_assert((XSHUT_MASK & EXISTING_MASK) == 0, "XSHUT pin conflict");
_Static_assert(FRONT_ADDR != REAR_ADDR && FRONT_ADDR != DEFAULT_ADDR &&
                   REAR_ADDR != DEFAULT_ADDR,
               "Sensors require distinct non-default addresses");

static const char *TAG = "RANGE_DIAG";
typedef enum { MODE_NONE, MODE_SINGLE, MODE_DUAL } diag_mode_t;
typedef struct {
  vl53l0x_handle_t handle;
  bool ready;
  unsigned samples, valid;
} sensor_slot_t;
static i2c_master_bus_handle_t bus;
static sensor_slot_t slots[2];
static diag_mode_t mode;
static bool active;
static bool xshut_configured;
static int64_t deadline_us;
static bool monitor = true;

static const char *mode_name(void) {
  return mode == MODE_DUAL ? "dual" : mode == MODE_SINGLE ? "single" : "idle";
}

static esp_err_t ensure_bus(void) {
  if (bus)
    return ESP_OK;
  const i2c_master_bus_config_t cfg = {
      .i2c_port = I2C_NUM_0,
      .scl_io_num = GPIO_NUM_9,
      .sda_io_num = GPIO_NUM_10,
      .clk_source = I2C_CLK_SRC_DEFAULT,
      .glitch_ignore_cnt = 7,
      .flags.enable_internal_pullup = false,
  };
  return i2c_new_master_bus(&cfg, &bus);
}

static esp_err_t identity(uint8_t address) {
  esp_err_t err = i2c_master_probe(bus, address, 100);
  ESP_LOGI(TAG, "PROBE address=0x%02x result=%s", address,
           esp_err_to_name(err));
  if (err != ESP_OK)
    return err;
  const i2c_device_config_t cfg = {
      .dev_addr_length = I2C_ADDR_BIT_LEN_7,
      .device_address = address,
      .scl_speed_hz = 100000,
  };
  i2c_master_dev_handle_t dev = NULL;
  err = i2c_master_bus_add_device(bus, &cfg, &dev);
  if (err != ESP_OK)
    return err;
  const uint8_t reg = 0xc0;
  uint8_t id[3] = {0};
  err = i2c_master_transmit_receive(dev, &reg, 1, id, sizeof(id), 100);
  ESP_LOGI(TAG, "IDENT address=0x%02x C0_C1_C2=%02x/%02x/%02x result=%s",
           address, id[0], id[1], id[2], esp_err_to_name(err));
  esp_err_t removed = i2c_master_bus_rm_device(dev);
  if (err == ESP_OK && id[0] != 0xee)
    return ESP_ERR_NOT_SUPPORTED;
  return err != ESP_OK ? err : removed;
}

static esp_err_t probe(void) {
  esp_err_t err = ensure_bus();
  if (err != ESP_OK)
    return err;
  if (mode != MODE_DUAL)
    return identity(DEFAULT_ADDR);
  err = identity(FRONT_ADDR);
  esp_err_t rear = identity(REAR_ADDR);
  return err != ESP_OK ? err : rear;
}

static esp_err_t configure_sensor(sensor_slot_t *slot, const char *name) {
  const char *step = "init";
  esp_err_t err = vl53l0x_init(slot->handle);
  vl53l0x_ref_calibration_t ref = {0};
  if (err == ESP_OK) {
    step = "reference-calibration";
    err = vl53l0x_perform_ref_calibration(slot->handle, &ref);
  }
  if (err == ESP_OK) {
    step = "default-profile";
    err = vl53l0x_set_profile(slot->handle, VL53L0X_PROFILE_HIGH_SPEED);
  }
  if (err == ESP_OK) {
    step = "single-mode";
    err = vl53l0x_set_mode(slot->handle, VL53L0X_MODE_SINGLE);
  }
  slot->ready = err == ESP_OK;
  ESP_LOGI(TAG, "INIT sensor=%s step=%s result=%s ready=%d", name, step,
           esp_err_to_name(err), slot->ready);
  return err;
}

static esp_err_t clear_slots(void) {
  active = false;
  guard_sample(0, false, 0);
  guard_sample(1, false, 0);
  for (unsigned i = 0; i < 2; ++i) {
    if (slots[i].handle) {
      esp_err_t err = vl53l0x_destroy(slots[i].handle);
      if (err != ESP_OK)
        return err;
    }
    slots[i] = (sensor_slot_t){0};
  }
  mode = MODE_NONE;
  return ESP_OK;
}

static esp_err_t initialize_single(void) {
  if (mode == MODE_DUAL) {
    ESP_LOGW(TAG,
             "Use range dual start; power off before changing sensor wiring");
    return ESP_ERR_INVALID_STATE;
  }
  esp_err_t err = probe();
  if (err != ESP_OK || slots[0].ready)
    return err;
  if (!slots[0].handle)
    err = vl53l0x_create(&slots[0].handle, bus);
  if (err == ESP_OK)
    err = configure_sensor(&slots[0], "single");
  if (err == ESP_OK)
    mode = MODE_SINGLE;
  return err;
}

static esp_err_t set_xshut(bool front_on, bool rear_on) {
  esp_err_t err;
  if (!xshut_configured) {
    // Configure once; subsequent changes update only the output latches.
    err = gpio_set_level(FRONT_XSHUT, 0);
    if (err == ESP_OK)
      err = gpio_set_level(REAR_XSHUT, 0);
    const gpio_config_t cfg = {
        .pin_bit_mask = XSHUT_MASK,
        .mode = GPIO_MODE_INPUT_OUTPUT_OD,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    if (err == ESP_OK)
      err = gpio_config(&cfg);
    if (err != ESP_OK)
      return err;
    xshut_configured = true;
  }
  err = gpio_set_level(FRONT_XSHUT, front_on);
  if (err == ESP_OK)
    err = gpio_set_level(REAR_XSHUT, rear_on);
  if (err != ESP_OK)
    return err;
  vTaskDelay(pdMS_TO_TICKS(10));
  ESP_LOGI(TAG,
           "XSHUT release_front=%d release_rear=%d pad_front=%d pad_rear=%d "
           "(digital only)",
           front_on, rear_on, gpio_get_level(FRONT_XSHUT),
           gpio_get_level(REAR_XSHUT));
  return ESP_OK;
}

static void reset_check(void) {
  if (ensure_bus() != ESP_OK || clear_slots() != ESP_OK)
    return;
  const bool states[4][2] = {
      {false, false}, {true, false}, {false, true}, {true, true}};
  for (unsigned i = 0; i < 4; ++i) {
    esp_err_t err = set_xshut(states[i][0], states[i][1]);
    if (err != ESP_OK)
      break;
    err = i2c_master_probe(bus, DEFAULT_ADDR, 100);
    ESP_LOGI(TAG, "RESETCHECK front_on=%d rear_on=%d default_address=%s",
             states[i][0], states[i][1], esp_err_to_name(err));
  }
  (void)set_xshut(false, false);
  ESP_LOGI(
      TAG,
      "RESETCHECK done; both held reset, no address changes or motor commands");
}

static esp_err_t initialize_dual(void) {
  if (mode == MODE_DUAL && slots[0].ready && slots[1].ready)
    return probe();
  esp_err_t err = ensure_bus();
  if (err != ESP_OK)
    return err;
  err = clear_slots();
  if (err != ESP_OK)
    return err;

  // Zero holds reset; one releases to the module's own safe-voltage pull-up.
  err = set_xshut(false, false);
  if (err != ESP_OK)
    return err;
  const char *step = "both-held-reset";
  esp_err_t held = i2c_master_probe(bus, DEFAULT_ADDR, 100);
  if (held != ESP_ERR_NOT_FOUND) {
    (void)gpio_dump_io_configuration(stdout, XSHUT_MASK);
    ESP_LOGE(TAG,
             "XSHUT reset check failed: expected no 0x29 reply, got %s; check "
             "both XSHUT wires",
             esp_err_to_name(held));
    err = ESP_ERR_INVALID_STATE;
    goto failed;
  }
  for (unsigned i = 0; i < 2; ++i) {
    const uint8_t address = i == 0 ? FRONT_ADDR : REAR_ADDR;
    const char *name = i == 0 ? "front" : "rear";
    step = i == 0 ? "front-release" : "rear-release";
    err = set_xshut(true, i != 0);
    if (err != ESP_OK)
      goto failed;
    err = identity(DEFAULT_ADDR);
    if (err != ESP_OK)
      goto failed;
    step = i == 0 ? "front-address" : "rear-address";
    err = vl53l0x_create(&slots[i].handle, bus);
    if (err == ESP_OK)
      err = vl53l0x_set_address(slots[i].handle, bus, address);
    if (err != ESP_OK)
      goto failed;
    err = identity(address);
    if (err != ESP_OK)
      goto failed;
    if (i2c_master_probe(bus, DEFAULT_ADDR, 100) != ESP_ERR_NOT_FOUND) {
      err = ESP_ERR_INVALID_STATE;
      goto failed;
    }
    ESP_LOGI(TAG, "ADDRESS sensor=%s address=0x%02x assigned", name, address);
    step = i == 0 ? "front-configure" : "rear-configure";
    err = configure_sensor(&slots[i], name);
    if (err != ESP_OK)
      goto failed;
  }
  mode = MODE_DUAL;
  ESP_LOGI(
      TAG,
      "DUAL_READY front=0x30 rear=0x31; monitor ready; query guard status");
  return ESP_OK;

failed:
  ESP_LOGE(
      TAG,
      "DUAL_INIT step=%s failed=%s; keeping sensors reset, no automatic retry",
      step, esp_err_to_name(err));
  (void)set_xshut(false, false);
  (void)clear_slots();
  return err;
}

static void stop(void) {
  active = false;
  monitor = false;
  guard_sample(0, false, 0);
  guard_sample(1, false, 0);
  ESP_LOGI(TAG,
           "STOP mode=%s front_samples=%u front_valid=%u rear_samples=%u "
           "rear_valid=%u; query guard status",
           mode_name(), slots[0].samples, slots[0].valid, slots[1].samples,
           slots[1].valid);
}

static void start(void) {
  for (unsigned i = 0; i < 2; ++i)
    slots[i].samples = slots[i].valid = 0;
  active = true;
  deadline_us = esp_timer_get_time() + 30000000;
  ESP_LOGI(TAG, "START mode=%s duration=30s gap=20ms; motors unchanged",
           mode_name());
}

static void command(const char *line) {
  if (strncmp(line, "guard apply ", 12) == 0) {
    ESP_LOGI(TAG, "GUARD_APPLY ok=%d", guard_apply_form(line + 12));
    guard_log_status();
  } else if (strcmp(line, "guard status") == 0) {
    guard_log_status();
  } else if (strcmp(line, "range monitor") == 0) {
    monitor = true;
  } else if (strcmp(line, "range pins") == 0) {
    ESP_LOGI(
        TAG,
        "PINS fw=1.5.2-cliff-always-on SDA=GPIO10 SCL=GPIO9 FRONT_XSHUT=GPIO0 "
        "REAR_XSHUT=GPIO1; continuous monitor owns XSHUT; query guard status");
  } else if (strcmp(line, "range io") == 0) {
    (void)gpio_dump_io_configuration(stdout, XSHUT_MASK);
  } else if (strcmp(line, "range resetcheck") == 0) {
    reset_check();
  } else if (strcmp(line, "range probe") == 0) {
    (void)probe();
  } else if (strcmp(line, "range start") == 0) {
    if (initialize_single() == ESP_OK)
      start();
  } else if (strcmp(line, "range dual") == 0 ||
             strcmp(line, "range dual start") == 0) {
    active = false;
    if (initialize_dual() == ESP_OK && strcmp(line, "range dual start") == 0)
      start();
  } else if (strcmp(line, "range stop") == 0) {
    stop();
  } else if (strcmp(line, "range status") == 0) {
    ESP_LOGI(TAG,
             "STATUS fw=1.5.2-cliff-always-on mode=%s active=%d front_ready=%d "
             "rear_ready=%d guard_state=query_guard_status",
             mode_name(), active, slots[0].ready, slots[1].ready);
  } else if (line[0]) {
    ESP_LOGW(
        TAG,
        "Use range pins/io/resetcheck/probe/start/dual/dual start/stop/status");
  }
}

static void task(void *arg) {
  char line[768];
  size_t used = 0;
  bool overflow = false;
  int64_t next_us = 0;
  // Background sensor initialization is enabled; motor protection stays on;
  // calibration is required before motion.
  ESP_LOGI(
      TAG,
      "AVAILABLE fw=1.5.2-cliff-always-on; continuous dual monitor starts; "
      "protection always on; uncalibrated or invalid ranges block motion");
  for (;;) {
    uint8_t data[64];
    int n = usb_serial_jtag_read_bytes(data, sizeof(data), pdMS_TO_TICKS(50));
    for (int i = 0; i < n; ++i) {
      if (data[i] == '\r' || data[i] == '\n') {
        if (used && !overflow) {
          line[used] = 0;
          command(line);
        }
        used = 0;
        overflow = false;
      } else if (data[i] >= 32 && data[i] < 127) {
        if (used < sizeof(line) - 1 && !overflow)
          line[used++] = data[i];
        else
          overflow = true;
      }
    }
    const int64_t now = esp_timer_get_time();
    if (monitor && !active) {
      if (initialize_dual() == ESP_OK) {
        active = true;
        deadline_us = INT64_MAX;
      } else {
        guard_transport_fault();
        guard_sample(0, false, 0);
        guard_sample(1, false, 0);
        vTaskDelay(pdMS_TO_TICKS(2000));
      }
    }
    if (active && now >= deadline_us)
      stop();
    if (active && now >= next_us) {
      const unsigned count = mode == MODE_DUAL ? 2 : 1;
      for (unsigned i = 0; i < count; ++i) {
        vl53l0x_data_t sample = {0};
        esp_err_t err = vl53l0x_single_measure(slots[i].handle, &sample);
        ++slots[i].samples;
        guard_sample(i, err == ESP_OK && sample.valid, sample.distance_mm);
        if (err == ESP_OK) {
          if (sample.valid)
            ++slots[i].valid;
          ESP_LOGI(TAG, "SAMPLE sensor=%s n=%u valid=%d mm=%u status=%u",
                   mode == MODE_SINGLE ? "single"
                   : i == 0            ? "front"
                                       : "rear",
                   slots[i].samples, sample.valid, sample.distance_mm,
                   sample.range_status);
        } else {
          ESP_LOGE(TAG,
                   "MEASURE sensor=%u failed=%s; stopped and retrying monitor; "
                   "safety lock retained",
                   i, esp_err_to_name(err));
          guard_transport_fault();
          active = false;
          guard_sample(0, false, 0);
          guard_sample(1, false, 0);
          for (unsigned j = 0; j < 2; ++j)
            slots[j].ready = false;
          vTaskDelay(pdMS_TO_TICKS(500));
          break;
        }
      }
      next_us = esp_timer_get_time() + 20000;
    }
  }
}

void range_diag_start_task(void) {
  ESP_ERROR_CHECK(xTaskCreate(task, "range_diag", 8192, NULL, 2, NULL) == pdPASS
                      ? ESP_OK
                      : ESP_ERR_NO_MEM);
}
