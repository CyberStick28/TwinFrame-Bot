#include "guard_service.h"
#include "cliff_guard.hpp"
extern "C" {
#include "motor_control.h"
}
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
static cliff::Config config{};
static cliff::State state{};
static cliff::Sample samples[2]{};
static cliff::Sample history[2][8]{};
static unsigned counts[2]{};
static bool maintenance;
static bool measured[2]{};
static uint8_t notice, event_id, announced;
static bool fault_announced;
static void publish_notice(uint8_t value) {
  notice = value;
  ++event_id;
}
static cliff::Reason reason = cliff::Reason::Disabled;
static uint64_t now_ms() { return esp_timer_get_time() / 1000; }

static bool valid_saved(cliff::Config c) {
  if ((c.front.calibrated && !c.front.reference_mm) ||
      (c.rear.calibrated && !c.rear.reference_mm))
    return false;
  c.front.calibrated = c.rear.calibrated = true;
  if (!c.front.reference_mm)
    c.front.reference_mm = 1;
  if (!c.rear.reference_mm)
    c.rear.reference_mm = 1;
  return cliff::valid_config(c);
}
extern "C" void guard_init(void) {
  cliff::Config loaded{};
  loaded.front = {false, 0, 20, 50, 5};
  loaded.rear = {false, 0, 20, 50, 5};
  loaded.stale_ms = 500;
  loaded.speed_limit = 350;
  loaded.slow_limit = 200;
  nvs_handle_t n;
  if (nvs_open("cliff", NVS_READONLY, &n) == ESP_OK) {
    cliff::Config saved{};
    size_t size = sizeof(saved);
    if (nvs_get_blob(n, "cfg_v1", &saved, &size) == ESP_OK &&
        size == sizeof(saved) && valid_saved(saved))
      loaded = saved;
    nvs_close(n);
  }
  loaded.enabled = true;
  portENTER_CRITICAL(&lock);
  config = loaded;
  state = {};
  portEXIT_CRITICAL(&lock);
}
extern "C" void guard_sample(unsigned side, bool valid, unsigned mm) {
  if (side > 1)
    return;
  portENTER_CRITICAL(&lock);
  samples[side] = {valid && mm > 0 && mm < 8190, static_cast<uint16_t>(mm),
                   now_ms()};
  if (samples[side].valid) {
    measured[side] = true;
    history[side][counts[side] % 8] = samples[side];
    ++counts[side];
  } else
    counts[side] = 0;
  portEXIT_CRITICAL(&lock);
}
extern "C" bool guard_filter(float *left, float *right, float *cap) {
  portENTER_CRITICAL(&lock);
  if (maintenance) {
    *left = *right = *cap = 0;
    portEXIT_CRITICAL(&lock);
    return false;
  }
  if (!measured[0] || !measured[1]) {
    const bool requested = *left != 0 || *right != 0;
    *left = *right = *cap = 0;
    reason = cliff::Reason::Invalid;
    portEXIT_CRITICAL(&lock);
    return !requested;
  }
  const bool forward = *left > 0 || *right > 0,
             backward = *left < 0 || *right < 0;
  auto out = cliff::apply(state, config, samples[0], samples[1], now_ms(),
                          lroundf(*left * 1000), lroundf(*right * 1000));
  reason = out.reason;
  const bool blocked =
      out.left == 0 && out.right == 0 && (*left != 0 || *right != 0);
  // Publish on the latch transition, including a risk found after the drive
  // target became zero.
  const bool front_new = state.front_latched && !(announced & 1);
  const bool rear_new = state.rear_latched && !(announced & 2);
  if (front_new || rear_new) {
    const uint8_t kind = (forward && front_new)    ? GUARD_NOTICE_FRONT
                         : (backward && rear_new)  ? GUARD_NOTICE_REAR
                         : (front_new && rear_new) ? GUARD_NOTICE_FAULT
                         : front_new               ? GUARD_NOTICE_FRONT
                                                   : GUARD_NOTICE_REAR;
    announced |= (front_new ? 1 : 0) | (rear_new ? 2 : 0);
    publish_notice(kind);
  }
  *left = out.left / 1000.f;
  *right = out.right / 1000.f;
  *cap = out.pwm_cap / 1000.f;
  portEXIT_CRITICAL(&lock);
  return !blocked;
}
extern "C" void guard_transport_fault(void) {
  portENTER_CRITICAL(&lock);
  if (measured[0] && measured[1]) {
    samples[0].valid = samples[1].valid = false;
    state.front_latched = state.rear_latched = true;
    if (!fault_announced) {
      fault_announced = true;
      announced = 3;
      publish_notice(GUARD_NOTICE_FAULT);
    }
  }
  portEXIT_CRITICAL(&lock);
  motor_control_stop_all();
}

extern "C" guard_link_snapshot_t guard_link_snapshot(void) {
  portENTER_CRITICAL(&lock);
  const auto now = now_ms();
  const bool fv = samples[0].valid && samples[0].time_ms <= now &&
                  now - samples[0].time_ms <= config.stale_ms;
  const bool rv = samples[1].valid && samples[1].time_ms <= now &&
                  now - samples[1].time_ms <= config.stale_ms;
  guard_link_snapshot_t result{};
  result.flags = (config.enabled ? GUARD_ENABLED : 0) |
                 (fv ? GUARD_FRONT_VALID : 0) | (rv ? GUARD_REAR_VALID : 0) |
                 (config.front.calibrated ? GUARD_FRONT_CALIBRATED : 0) |
                 (config.rear.calibrated ? GUARD_REAR_CALIBRATED : 0) |
                 (state.front_latched ? GUARD_FRONT_LOCKED : 0) |
                 (state.rear_latched ? GUARD_REAR_LOCKED : 0) |
                 (maintenance ? GUARD_BUSY : 0);
  result.notice = notice;
  result.event_id = event_id;
  result.front_mm = samples[0].mm;
  result.rear_mm = samples[1].mm;
  result.front_base_mm = config.front.reference_mm;
  result.rear_base_mm = config.rear.reference_mm;
  portEXIT_CRITICAL(&lock);
  return result;
}
static void json(char *buf, size_t len) {
  portENTER_CRITICAL(&lock);
  const auto c = config;
  const auto f = samples[0], r = samples[1];
  const auto st = state;
  const unsigned last_notice = notice, last_event_id = event_id;
  const auto why = reason;
  portEXIT_CRITICAL(&lock);
  snprintf(
      buf, len,
      "{\"enabled\":%s,\"front\":%u,\"rear\":%u,\"front_valid\":%s,\"rear_"
      "valid\":%s,\"front_age\":%llu,\"rear_age\":%llu,\"front_base\":%u,"
      "\"rear_base\":%u,\"front_calibrated\":%s,\"rear_calibrated\":%s,"
      "\"front_slow\":%u,\"rear_slow\":%u,\"front_stop\":%u,\"rear_stop\":"
      "%u,\"hysteresis\":%u,\"stale\":%lu,\"speed\":%u,\"slow_speed\":%u,"
      "\"front_latched\":%s,\"rear_latched\":%s,\"reason\":%d,\"notice\":%u,"
      "\"notice_id\":%u}",
      c.enabled ? "true" : "false", f.mm, r.mm, f.valid ? "true" : "false",
      r.valid ? "true" : "false", (unsigned long long)(now_ms() - f.time_ms),
      (unsigned long long)(now_ms() - r.time_ms), c.front.reference_mm,
      c.rear.reference_mm, c.front.calibrated ? "true" : "false",
      c.rear.calibrated ? "true" : "false", c.front.slow_delta_mm,
      c.rear.slow_delta_mm, c.front.stop_delta_mm, c.rear.stop_delta_mm,
      c.front.hysteresis_mm, (unsigned long)c.stale_ms, c.speed_limit / 10,
      c.slow_limit / 10, st.front_latched ? "true" : "false",
      st.rear_latched ? "true" : "false", int(why), last_notice, last_event_id);
}
extern "C" void guard_log_status(void) {
  char b[900];
  json(b, sizeof(b));
  ESP_LOGI("CLIFF_GUARD", "%s", b);
}
static esp_err_t get(httpd_req_t *req) {
  char b[900];
  json(b, sizeof(b));
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_sendstr(req, b);
}
static bool value(const char *body, const char *key, unsigned lo, unsigned hi,
                  unsigned &out) {
  char v[24];
  if (httpd_query_key_value(body, key, v, sizeof(v)) != ESP_OK || v[0] < '0' ||
      v[0] > '9')
    return false;
  char *end;
  unsigned long x = strtoul(v, &end, 10);
  if (*end || x < lo || x > hi)
    return false;
  out = x;
  return true;
}
static bool calibrate(unsigned side, cliff::Config &c) {
  bool ok = true;
  unsigned sum = 0, min = 65535, max = 0;
  const auto now = now_ms();
  portENTER_CRITICAL(&lock);
  if (counts[side] < 8)
    ok = false;
  for (auto s : history[side]) {
    if (!s.valid || now < s.time_ms || now - s.time_ms > 2000)
      ok = false;
    sum += s.mm;
    if (s.mm < min)
      min = s.mm;
    if (s.mm > max)
      max = s.mm;
  }
  portEXIT_CRITICAL(&lock);
  if (!ok || max - min > 8)
    return false;
  auto &cfg = side == 0 ? c.front : c.rear;
  cfg.reference_mm = sum / 8;
  cfg.calibrated = true;
  return true;
}
extern "C" bool guard_apply_form(const char *body) {
  char op[32];
  if (httpd_query_key_value(body, "op", op, sizeof(op)) != ESP_OK)
    return false;
  if (strcmp(op, "disable") == 0)
    return false;
  if (strcmp(op, "enable") == 0)
    return true; // Always on; compatibility request never unlocks.
  const auto before = motor_control_status();
  const bool was_stopped =
      before.owner < 0 && before.left_output == 0 && before.right_output == 0;
  // Hold the output gate throughout parameter changes and cancel existing
  // motion.
  portENTER_CRITICAL(&lock);
  if (maintenance) {
    portEXIT_CRITICAL(&lock);
    return false;
  }
  maintenance = true;
  auto next = config;
  portEXIT_CRITICAL(&lock);
  motor_control_stop_all();
  vTaskDelay(pdMS_TO_TICKS(40));
  const auto motor = motor_control_status();
  bool ok = motor.left_output == 0 && motor.right_output == 0;
  bool save = false;
  if (ok && strcmp(op, "save") == 0) {
    unsigned fs, rs, fp, rp, h, t, v, sv;
    ok = value(body, "front_slow", 1, 1000, fs) &&
         value(body, "rear_slow", 1, 1000, rs) &&
         value(body, "front_stop", 2, 2000, fp) &&
         value(body, "rear_stop", 2, 2000, rp) &&
         value(body, "hysteresis", 0, 500, h) &&
         value(body, "stale", 100, 2000, t) &&
         value(body, "speed", 1, 100, v) &&
         value(body, "slow_speed", 1, 100, sv);
    if (ok) {
      next.front.slow_delta_mm = fs;
      next.rear.slow_delta_mm = rs;
      next.front.stop_delta_mm = fp;
      next.rear.stop_delta_mm = rp;
      next.front.hysteresis_mm = next.rear.hysteresis_mm = h;
      next.stale_ms = t;
      next.speed_limit = v * 10;
      next.slow_limit = sv * 10;
      next.enabled = true;
      ok = fs < fp && rs < rp && h < fs && h < rs && sv <= v;
      save = ok;
    }
  } else if (ok && strcmp(op, "calibrate_front") == 0) {
    ok = was_stopped && calibrate(0, next);
    next.enabled = true;
    save = ok;
  } else if (ok && strcmp(op, "calibrate_rear") == 0) {
    ok = was_stopped && calibrate(1, next);
    next.enabled = true;
    save = ok;
  } else if (ok && strcmp(op, "ack") == 0) {
    portENTER_CRITICAL(&lock);
    ok = was_stopped && cliff::acknowledge(state, next, samples[0], samples[1],
                                           now_ms(), true);
    portEXIT_CRITICAL(&lock);
  } else
    ok = false;
  if (ok && save) {
    nvs_handle_t n;
    ok = nvs_open("cliff", NVS_READWRITE, &n) == ESP_OK;
    if (ok) {
      ok = nvs_set_blob(n, "cfg_v1", &next, sizeof(next)) == ESP_OK &&
           nvs_commit(n) == ESP_OK;
      nvs_close(n);
    }
  }
  portENTER_CRITICAL(&lock);
  if (ok) {
    next.enabled = true;
    config = next;
  }
  if (strcmp(op, "ack") == 0) {
    if (ok) {
      announced = 0;
      fault_announced = false;
      publish_notice(GUARD_NOTICE_UNLOCKED);
    } else
      publish_notice(GUARD_NOTICE_UNSAFE);
  }
  maintenance = false;
  portEXIT_CRITICAL(&lock);
  motor_control_stop_all();
  return ok;
}
static esp_err_t post(httpd_req_t *req) {
  if (req->content_len <= 0 || req->content_len >= 800)
    return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Bad request");
  char body[800] = {};
  int used = 0;
  while (used < req->content_len) {
    int n = httpd_req_recv(req, body + used, req->content_len - used);
    if (n <= 0)
      return ESP_FAIL;
    used += n;
  }
  if (!guard_apply_form(body))
    return httpd_resp_send_err(
        req, HTTPD_400_BAD_REQUEST,
        "保护为常开；参数无效、未标定或读数不安全时保持停车");
  return get(req);
}
extern "C" void guard_register_http(httpd_handle_t server) {
  httpd_uri_t a{};
  a.uri = "/api/guard";
  a.method = HTTP_GET;
  a.handler = get;
  ESP_ERROR_CHECK(httpd_register_uri_handler(server, &a));
  a.method = HTTP_POST;
  a.handler = post;
  ESP_ERROR_CHECK(httpd_register_uri_handler(server, &a));
}
