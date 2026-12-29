#include "upper_link.h"
#include "driver/uart.h"
#include "driver/usb_serial_jtag.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "guard_service.h"
#include "link_protocol.h"
#include "motor_control.h"
#include <string.h>
typedef struct {
  bool paired;
  uint32_t session;
  uint16_t seq;
  int64_t seen;
} upper_peer_t;
static upper_peer_t peer;
static const int64_t timeout_us = 350000;

static bool accept_frame(upper_peer_t *p, const link_frame_t *f, int64_t now) {
  if (!f->session)
    return false;
  if (p->paired && now - p->seen > timeout_us)
    p->paired = false;
  if (f->type == LINK_HELLO) {
    if (memcmp(f->data, "\0\0\0\0", 4))
      return false;
    if (p->paired && p->session == f->session &&
        !link_seq_newer(f->seq, p->seq))
      return false;
    *p = (upper_peer_t){
        .paired = true, .session = f->session, .seq = f->seq, .seen = now};
    return true;
  }
  if (!p->paired || p->session != f->session || !link_seq_newer(f->seq, p->seq))
    return false;
  int16_t t = (int16_t)(f->data[0] | f->data[1] << 8),
          s = (int16_t)(f->data[2] | f->data[3] << 8);
  if (f->type == LINK_DRIVE) {
    if (t < -1000 || t > 1000 || s < -1000 || s > 1000)
      return false;
  } else if (f->type == LINK_STOP || f->type == LINK_ARM ||
             f->type == LINK_GUARD_ACK) {
    if (t || s)
      return false;
  } else
    return false;
  p->seq = f->seq;
  p->seen = now;
  return true;
}

static void receive(const link_frame_t *f, void *unused) {
  const int64_t now = esp_timer_get_time();
  if (f->type == LINK_VOICE_DIAG) {
    // Diagnostics never refresh the watchdog, change sequence, or touch any
    // motor.
    if (peer.paired && f->session == peer.session && f->seq == peer.seq &&
        now - peer.seen <= timeout_us && usb_serial_jtag_is_connected())
      ESP_LOGI("LINK_TRACE",
               "VOICE_RX seq=%u seen_event=%u active_notice=%u phase=%u app=%u "
               "pending=%u",
               f->seq, f->data[0], f->data[1], f->data[2], f->data[3] & 15,
               f->data[3] >> 4);
    return;
  }
  const bool accepted = accept_frame(&peer, f, now);
  if (!peer.paired)
    motor_control_upper_seen(false);
  if (!accepted)
    return;
  static int last_t = 0, last_s = 0;
  const int t = f->data[0] | (int16_t)(f->data[1] << 8);
  const int steer = f->data[2] | (int16_t)(f->data[3] << 8);
  if (usb_serial_jtag_is_connected() &&
      ((f->type == LINK_DRIVE && (t != last_t || steer != last_s)) ||
       f->type == LINK_ARM || f->type == LINK_STOP ||
       f->type == LINK_GUARD_ACK))
    ESP_LOGI("LINK_TRACE", "CONTROL_RX type=%u seq=%u t=%d s=%d", f->type,
             f->seq, t, steer);
  if (f->type == LINK_DRIVE) {
    last_t = t;
    last_s = steer;
  }

  if (f->type == LINK_HELLO)
    motor_control_upper_seen(false);
  motor_control_upper_seen(true);
  if (f->type == LINK_HELLO)
    motor_control_release(MOTOR_UPPER_SOURCE);
  else if (f->type == LINK_STOP) {
    if (motor_control_status().mode == MOTOR_MODE_UPPER)
      motor_control_emergency_stop();
  } else if (f->type == LINK_ARM)
    motor_control_upper_arm();
  else if (f->type == LINK_GUARD_ACK) {
    // ACK is explicit, replay/session checked, stopped-only and never changes
    // owner mode.
    if (motor_control_status().mode == MOTOR_MODE_UPPER) {
      motor_control_release(
          MOTOR_UPPER_SOURCE); // Zero heartbeats may still own the stopped car.
      guard_apply_form("op=ack");
    }
  } else {
    int16_t t = (int16_t)(f->data[0] | f->data[1] << 8),
            s = (int16_t)(f->data[2] | f->data[3] << 8);
    motor_control_submit(MOTOR_UPPER_SOURCE, true, t / 1000.0f, s / 1000.0f);
  }
  motor_status_t state = motor_control_status();
  link_frame_t response = {
      .type = LINK_STATUS, .seq = f->seq, .session = f->session};
  response.data[0] = state.mode;
  response.data[1] = (state.upper_online ? 1 : 0) | (state.emergency ? 2 : 0) |
                     (state.owner >= 0 ? 4 : 0) | (state.timed_out ? 8 : 0) |
                     (state.upper_armed ? 16 : 0);
  response.data[2] = (uint8_t)(int8_t)(state.left_output * 100);
  response.data[3] = (uint8_t)(int8_t)(state.right_output * 100);
  uint8_t bytes[18];
  link_encode(&response, bytes);
  uart_write_bytes(UART_NUM_1, bytes, sizeof(bytes));
  const guard_link_snapshot_t g = guard_link_snapshot();
  static int last_event = -1, last_flags = -1;
  if ((last_event != g.event_id || (last_flags & 96) != (g.flags & 96)) &&
      usb_serial_jtag_is_connected())
    ESP_LOGI("LINK_TRACE",
             "GUARD_TX seq=%u event=%u notice=%u flags=%u mm=%u/%u", f->seq,
             g.event_id, g.notice, g.flags, g.front_mm, g.rear_mm);
  last_event = g.event_id;
  last_flags = g.flags;

  response.type = LINK_GUARD_STATUS;
  response.data[0] = g.flags;
  response.data[1] = g.notice;
  response.data[2] = g.event_id;
  response.data[3] = GUARD_LINK_VERSION;
  link_encode(&response, bytes);
  uart_write_bytes(UART_NUM_1, bytes, sizeof(bytes));
  response.type = LINK_GUARD_RANGES;
  response.data[0] = g.front_mm;
  response.data[1] = g.front_mm >> 8;
  response.data[2] = g.rear_mm;
  response.data[3] = g.rear_mm >> 8;
  link_encode(&response, bytes);
  uart_write_bytes(UART_NUM_1, bytes, sizeof(bytes));
  response.type = LINK_GUARD_BASES;
  response.data[0] = g.front_base_mm;
  response.data[1] = g.front_base_mm >> 8;
  response.data[2] = g.rear_base_mm;
  response.data[3] = g.rear_base_mm >> 8;
  link_encode(&response, bytes);
  uart_write_bytes(UART_NUM_1, bytes, sizeof(bytes));
}
static void task(void *unused) {
  link_parser_t parser = {0};
  uint8_t bytes[128];
  while (true) {
    int n =
        uart_read_bytes(UART_NUM_1, bytes, sizeof(bytes), pdMS_TO_TICKS(20));
    if (n > 0)
      link_feed(&parser, bytes, n, receive, NULL);
    if (peer.paired && esp_timer_get_time() - peer.seen > timeout_us) {
      peer.paired = false;
      parser.used = 0;
      motor_control_upper_seen(false);
    }
  }
}
void upper_link_init(void) {
  uart_config_t config = {.baud_rate = 115200,
                          .data_bits = UART_DATA_8_BITS,
                          .parity = UART_PARITY_DISABLE,
                          .stop_bits = UART_STOP_BITS_1,
                          .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
                          .source_clk = UART_SCLK_DEFAULT};
  ESP_ERROR_CHECK(uart_param_config(UART_NUM_1, &config));
  ESP_ERROR_CHECK(
      uart_set_pin(UART_NUM_1, 21, 20, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
  ESP_ERROR_CHECK(uart_driver_install(UART_NUM_1, 1024, 0, 0, NULL, 0));
  ESP_ERROR_CHECK(xTaskCreate(task, "upper_uart", 4096, NULL, 5, NULL) == pdPASS
                      ? ESP_OK
                      : ESP_ERR_NO_MEM);
}
bool upper_link_selftest(void) {
  upper_peer_t p = {0};
  link_frame_t f = {.type = LINK_DRIVE, .seq = 1, .session = 123};
  if (accept_frame(&p, &f, 10))
    return false;
  f.type = LINK_HELLO;
  if (!accept_frame(&p, &f, 20))
    return false;
  f.type = LINK_DRIVE;
  if (accept_frame(&p, &f, 30))
    return false;
  f.seq = 2;
  if (!accept_frame(&p, &f, 40))
    return false;
  f.seq = 3;
  f.data[1] = 0x7f;
  if (accept_frame(&p, &f, 50))
    return false;
  f.data[1] = 0;
  f.session = 124;
  if (accept_frame(&p, &f, 60))
    return false;
  f.session = 123;
  if (accept_frame(&p, &f, 400000))
    return false;
  f.type = LINK_HELLO;
  if (!accept_frame(&p, &f, 400010))
    return false;
  f.type = LINK_DRIVE;
  f.seq = 4;
  if (!accept_frame(&p, &f, 400020))
    return false;
  f.type = LINK_GUARD_ACK;
  f.seq = 5;
  if (!accept_frame(&p, &f, 400030))
    return false;
  if (accept_frame(&p, &f, 400040))
    return false;
  f.seq = 6;
  f.data[0] = 1;
  if (accept_frame(&p, &f, 400050))
    return false;
  f.data[0] = 0;
  f.session = 124;
  if (accept_frame(&p, &f, 400060))
    return false;
  f.session = 123;
  if (!accept_frame(&p, &f, 400070))
    return false;
  f.type = LINK_VOICE_DIAG;
  f.seq = 7;
  return !accept_frame(&p, &f, 400080);
}
