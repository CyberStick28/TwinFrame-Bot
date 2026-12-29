#include "motor_control.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "guard_service.h"
#include <math.h>

// Fixed original wiring. User confirmed MOTOR-A is LEFT and MOTOR-B is RIGHT.
// GPIO9/10 remain reserved for the replacement range sensor.
static const int motor_pins[] = {5, 6, 7, 8};
static const int64_t command_timeout_us = 350000;
static portMUX_TYPE state_lock = portMUX_INITIALIZER_UNLOCKED;
static motor_status_t state = {.owner = -1, .mode = MOTOR_MODE_UPPER};
static int64_t last_command_us;
static unsigned command_epoch;

typedef struct {
  int positive_channel;
  bool reverse_polarity;
  int sign;
  unsigned duty;
  int64_t guard_until;
  int64_t boost_until;
} wheel_t;

static void clear_command_locked(bool timeout) {
  ++command_epoch;
  state.owner = -1;
  state.throttle = 0;
  state.steer = 0;
  state.timed_out = timeout;
  state.upper_armed = false;
  last_command_us = 0;
}

void motor_control_stop_all(void) {
  portENTER_CRITICAL(&state_lock);
  clear_command_locked(false);
  portEXIT_CRITICAL(&state_lock);
}

void motor_control_release(int source) {
  portENTER_CRITICAL(&state_lock);
  if (state.owner == source)
    clear_command_locked(false);
  portEXIT_CRITICAL(&state_lock);
}

bool motor_control_submit(int source, bool active, float throttle,
                          float steer) {
  if (!isfinite(throttle) || !isfinite(steer) || fabsf(throttle) > 1 ||
      fabsf(steer) > 1)
    return false;
  const int64_t now = esp_timer_get_time();
  portENTER_CRITICAL(&state_lock);
  if (state.owner >= 0 && now - last_command_us > command_timeout_us) {
    clear_command_locked(true);
  }
  const bool upper = source == MOTOR_UPPER_SOURCE;
  bool accepted =
      !state.emergency &&
      (upper ? state.mode == MOTOR_MODE_UPPER && state.upper_online
             : state.mode == MOTOR_MODE_PHONE) &&
      (!upper || state.upper_armed || (throttle == 0 && steer == 0)) &&
      (state.owner < 0 || state.owner == source);
  if (accepted) {
    if (active) {
      state.owner = source;
      state.throttle = throttle;
      state.steer = steer;
      state.timed_out = false;
      last_command_us = now;
    } else {
      clear_command_locked(false);
    }
  }
  portEXIT_CRITICAL(&state_lock);
  return accepted;
}

void motor_control_set_mode(motor_mode_t mode) {
  if (mode != MOTOR_MODE_UPPER && mode != MOTOR_MODE_PHONE)
    return;
  portENTER_CRITICAL(&state_lock);
  clear_command_locked(false);
  state.mode = mode;
  state.emergency = false;
  portEXIT_CRITICAL(&state_lock);
}

void motor_control_emergency_stop(void) {
  portENTER_CRITICAL(&state_lock);
  clear_command_locked(false);
  state.emergency = true;
  portEXIT_CRITICAL(&state_lock);
}

void motor_control_phone_disconnect(void) {
  portENTER_CRITICAL(&state_lock);
  if (state.owner != MOTOR_UPPER_SOURCE)
    clear_command_locked(false);
  portEXIT_CRITICAL(&state_lock);
}

void motor_control_upper_seen(bool online) {
  portENTER_CRITICAL(&state_lock);
  state.upper_online = online;
  if (!online)
    state.upper_armed = false;
  if (!online && state.owner == MOTOR_UPPER_SOURCE)
    clear_command_locked(true);
  portEXIT_CRITICAL(&state_lock);
}

void motor_control_upper_arm(void) {
  portENTER_CRITICAL(&state_lock);
  if (state.mode == MOTOR_MODE_UPPER && state.upper_online) {
    clear_command_locked(false);
    state.emergency = false;
    state.upper_armed = true;
  }
  portEXIT_CRITICAL(&state_lock);
}

motor_status_t motor_control_status(void) {
  const int64_t now = esp_timer_get_time();
  portENTER_CRITICAL(&state_lock);
  motor_status_t snapshot = state;
  snapshot.command_age_ms =
      last_command_us ? (unsigned)((now - last_command_us) / 1000) : 0;
  portEXIT_CRITICAL(&state_lock);
  return snapshot;
}

static void stop_wheel(wheel_t *wheel) {
  for (int i = wheel->positive_channel; i <= wheel->positive_channel + 1; ++i) {
    ESP_ERROR_CHECK(ledc_set_duty(LEDC_LOW_SPEED_MODE, i, 0));
    ESP_ERROR_CHECK(ledc_stop(LEDC_LOW_SPEED_MODE, i, 0));
  }
  wheel->sign = 0;
  wheel->duty = 0;
}

static float drive_wheel(wheel_t *wheel, float target, int64_t now, float cap) {
  if (fabsf(target) < 0.12f) {
    if (wheel->sign) {
      stop_wheel(wheel);
      wheel->guard_until = now + 30000;
    }
    return 0;
  }
  const int sign = target > 0 ? 1 : -1;
  if (wheel->sign && sign != wheel->sign) {
    stop_wheel(wheel);
    wheel->guard_until = now + 30000;
    return 0;
  }
  if (now < wheel->guard_until)
    return 0;
  if (!wheel->sign) {
    wheel->sign = sign;
    // Full drive briefly overcomes static friction, then PWM controls speed.
    wheel->boost_until = now + 120000;
  }
  const float fraction =
      fminf(cap, now < wheel->boost_until
                     ? 1.0f
                     : 0.60f + 0.40f * fminf(fabsf(target), 1.0f));
  const unsigned requested = (unsigned)lroundf(fraction * 1023.0f);
  if (requested != wheel->duty) {
    // Keep commands/status in vehicle coordinates; mirror only the physical
    // outputs.
    const int channel =
        wheel->positive_channel + ((sign < 0) != wheel->reverse_polarity);
    if (requested == 1023) {
      ESP_ERROR_CHECK(ledc_stop(LEDC_LOW_SPEED_MODE, channel, 1));
    } else {
      ESP_ERROR_CHECK(ledc_set_duty(LEDC_LOW_SPEED_MODE, channel, requested));
      ESP_ERROR_CHECK(ledc_update_duty(LEDC_LOW_SPEED_MODE, channel));
    }
    wheel->duty = requested;
  }
  return sign * (wheel->duty / 1023.0f);
}

static void control_task(void *unused) {
  wheel_t left = {.positive_channel = 0, .reverse_polarity = true};
  wheel_t right = {.positive_channel = 2};
  unsigned previous_epoch = 0;
  TickType_t last_wake = xTaskGetTickCount();
  while (true) {
    const int64_t now = esp_timer_get_time();
    portENTER_CRITICAL(&state_lock);
    if (state.owner >= 0 && now - last_command_us > command_timeout_us) {
      clear_command_locked(true);
    }
    const float throttle = state.throttle;
    const float steer = state.steer;
    const unsigned epoch = command_epoch;
    portEXIT_CRITICAL(&state_lock);

    if (epoch != previous_epoch) {
      stop_wheel(&left);
      stop_wheel(&right);
      left.guard_until = right.guard_until = now + 30000;
      previous_epoch = epoch;
    }

    float left_target = throttle + steer;
    float right_target = throttle - steer;
    const float scale =
        fmaxf(1.0f, fmaxf(fabsf(left_target), fabsf(right_target)));
    left_target /= scale;
    right_target /= scale;
    float cap = 1.0f;
    if (!guard_filter(&left_target, &right_target, &cap))
      motor_control_stop_all();
    const float left_output = drive_wheel(&left, left_target, now, cap);
    const float right_output = drive_wheel(&right, right_target, now, cap);
    portENTER_CRITICAL(&state_lock);
    state.left_output = left_output;
    state.right_output = right_output;
    portEXIT_CRITICAL(&state_lock);

    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(10));
  }
}

void motor_control_init(void) {
  for (int i = 0; i < 4; ++i)
    ESP_ERROR_CHECK(gpio_set_level(motor_pins[i], 0));
  gpio_config_t pins = {
      .pin_bit_mask = (1ULL << 5) | (1ULL << 6) | (1ULL << 7) | (1ULL << 8),
      .mode = GPIO_MODE_OUTPUT,
      .pull_down_en = GPIO_PULLDOWN_ENABLE,
      .pull_up_en = GPIO_PULLUP_DISABLE,
      .intr_type = GPIO_INTR_DISABLE,
  };
  ESP_ERROR_CHECK(gpio_config(&pins));
  ledc_timer_config_t timer = {
      .speed_mode = LEDC_LOW_SPEED_MODE,
      .duty_resolution = LEDC_TIMER_10_BIT,
      .timer_num = LEDC_TIMER_0,
      .freq_hz = 20000,
      .clk_cfg = LEDC_AUTO_CLK,
  };
  ESP_ERROR_CHECK(ledc_timer_config(&timer));
  for (int i = 0; i < 4; ++i) {
    ledc_channel_config_t channel = {
        .gpio_num = motor_pins[i],
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = i,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = LEDC_TIMER_0,
        .duty = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&channel));
    ESP_ERROR_CHECK(ledc_stop(LEDC_LOW_SPEED_MODE, i, 0));
  }
  BaseType_t result =
      xTaskCreate(control_task, "car_control", 4096, NULL, 10, NULL);
  ESP_ERROR_CHECK(result == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
}
