#include "driver/usb_serial_jtag.h"
#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "guard_service.h"
#include "link_protocol.h"
#include "motor_control.h"
#include "nvs_flash.h"
#include "range_diag.h"
#include "upper_link.h"
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

#define AP_SSID "Xiaozhi-C3"
#include "local_wifi.h"
_Static_assert(sizeof(AP_PASSWORD) >= 13 && sizeof(AP_PASSWORD) <= 64, "Use 12-63 bytes");
static const char *TAG = "CAR_REMOTE";
extern const unsigned char index_start[] asm("_binary_index_html_start");
extern const unsigned char index_end[] asm("_binary_index_html_end");

static esp_err_t index_handler(httpd_req_t *req) {
  httpd_resp_set_type(req, "text/html; charset=utf-8");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_send(req, (const char *)index_start,
                         index_end - index_start - 1);
}

static void status_json(char *payload, size_t size, bool accepted,
                        bool mode_ack) {
  const motor_status_t s = motor_control_status();
  snprintf(payload, size,
           "{\"ok\":%s,\"mode_ack\":%s,\"mode\":\"%s\",\"upper_online\":%s,"
           "\"emergency\":%s,"
           "\"active\":%s,\"timed_out\":%s,\"left\":%.3f,\"right\":%.3f,"
           "\"version\":\"1.5.2-cliff-always-on\"}",
           accepted ? "true" : "false", mode_ack ? "true" : "false",
           s.mode == MOTOR_MODE_UPPER ? "upper" : "phone",
           s.upper_online ? "true" : "false", s.emergency ? "true" : "false",
           s.owner >= 0 ? "true" : "false", s.timed_out ? "true" : "false",
           s.left_output, s.right_output);
}
static esp_err_t status_handler(httpd_req_t *req) {
  char payload[512];
  status_json(payload, sizeof(payload), true, false);
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_sendstr(req, payload);
}

static esp_err_t ws_handler(httpd_req_t *req) {
  const int fd = httpd_req_to_sockfd(req);
  httpd_ws_frame_t frame = {0};
  esp_err_t result = httpd_ws_recv_frame(req, &frame, 0);
  if (result != ESP_OK || frame.type != HTTPD_WS_TYPE_BINARY ||
      frame.len != 9) {
    motor_control_release(fd);
    return ESP_FAIL;
  }
  uint8_t payload[9];
  frame.payload = payload;
  result = httpd_ws_recv_frame(req, &frame, frame.len);
  if (result != ESP_OK) {
    motor_control_release(fd);
    return result;
  }
  // Wire format: active byte, little-endian float32 throttle, float32 steer.
  // ESP32-C3 is little-endian. memcpy avoids unaligned float accesses.
  float throttle, steer;
  memcpy(&throttle, payload + 1, sizeof(throttle));
  memcpy(&steer, payload + 5, sizeof(steer));
  const bool valid = payload[0] <= 5 && isfinite(throttle) && isfinite(steer) &&
                     fabsf(throttle) <= 1.0f && fabsf(steer) <= 1.0f;
  if (!valid) {
    motor_control_release(fd);
    return ESP_FAIL;
  }
  bool accepted = true;
  switch (payload[0]) {
  case 0:
    motor_control_release(fd);
    break;
  case 1:
    accepted = motor_control_submit(fd, true, throttle, steer);
    break;
  case 2:
    motor_control_set_mode(MOTOR_MODE_UPPER);
    break;
  case 3:
    motor_control_set_mode(MOTOR_MODE_PHONE);
    break;
  case 4:
    motor_control_emergency_stop();
    break;
  case 5:
    break; // Status polling never releases or stops the upper controller.
  }
  char reply[512];
  status_json(reply, sizeof(reply), accepted,
              payload[0] == 2 || payload[0] == 3);
  httpd_ws_frame_t response = {
      .final = true,
      .type = HTTPD_WS_TYPE_TEXT,
      .payload = (uint8_t *)reply,
      .len = strlen(reply),
  };
  result = httpd_ws_send_frame(req, &response);
  if (result != ESP_OK)
    motor_control_release(fd);
  return result;
}

static void close_session(httpd_handle_t server, int fd) {
  motor_control_release(fd);
  close(fd);
}

static void wifi_event(void *arg, esp_event_base_t base, int32_t event_id,
                       void *data) {
  if (event_id == WIFI_EVENT_AP_START) {
    ESP_LOGI(TAG, "WIFI_EVENT_AP_START received");
  } else if (event_id == WIFI_EVENT_AP_STOP) {
    motor_control_phone_disconnect();
    ESP_LOGW(TAG, "WIFI_EVENT_AP_STOP received");
  } else if (event_id == WIFI_EVENT_AP_STADISCONNECTED) {
    motor_control_phone_disconnect();
    ESP_LOGI(TAG, "Phone disconnected; upper control is independent");
  } else if (event_id == WIFI_EVENT_AP_STACONNECTED) {
    ESP_LOGI(TAG, "Phone connected");
  }
}

static bool check_stop_logic(void) {
  // Only ZERO-speed requests: these checks do not energize motors.
  const int phone = 10000;
  bool passed = link_protocol_selftest() && upper_link_selftest();
  passed = passed && motor_control_status().mode == MOTOR_MODE_UPPER;
  passed = passed && !motor_control_submit(phone, true, 0, 0);
  passed = passed && !motor_control_submit(MOTOR_UPPER_SOURCE, true, 0, 0);
  motor_control_upper_seen(true);
  passed = passed && motor_control_submit(MOTOR_UPPER_SOURCE, true, 0, 0);
  motor_control_phone_disconnect();
  passed = passed && motor_control_status().owner == MOTOR_UPPER_SOURCE;
  motor_control_set_mode(MOTOR_MODE_PHONE);
  passed = passed && motor_control_status().owner == -1;
  passed = passed && !motor_control_submit(MOTOR_UPPER_SOURCE, true, 0, 0);
  passed = passed && motor_control_submit(phone, true, 0, 0);
  passed = passed && !motor_control_submit(phone + 1, true, 0, 0);
  motor_control_release(phone + 1);
  passed = passed && motor_control_status().owner == phone;
  motor_control_emergency_stop();
  passed = passed && motor_control_status().owner == -1 &&
           motor_control_status().emergency;
  passed = passed && !motor_control_submit(phone, true, 0, 0);
  motor_control_set_mode(MOTOR_MODE_UPPER);
  motor_control_upper_arm();
  passed = passed && motor_control_status().upper_armed;
  motor_control_set_mode(MOTOR_MODE_UPPER);
  passed = passed && !motor_control_status().upper_armed;
  passed = passed && motor_control_submit(MOTOR_UPPER_SOURCE, true, 0, 0);
  motor_control_upper_seen(false);
  passed = passed && motor_control_status().owner == -1;
  motor_control_set_mode(MOTOR_MODE_PHONE);
  passed = passed && motor_control_submit(phone, true, 0, 0);
  vTaskDelay(pdMS_TO_TICKS(500));
  motor_status_t result = motor_control_status();
  passed = passed && result.owner == -1 && result.timed_out &&
           result.left_output == 0 && result.right_output == 0;
  motor_control_set_mode(MOTOR_MODE_UPPER);
  ESP_LOGI(
      TAG,
      "BOOTCHECK CRC/parser/replay/modes/stop/timeout: %s (zero speed only)",
      passed ? "PASS" : "FAIL");
  return passed;
}

static void diagnostic_task(void *arg) {
  esp_netif_t *ap = arg;
  while (true) {
    if (usb_serial_jtag_is_connected()) {
      esp_netif_ip_info_t address;
      wifi_sta_list_t stations = {0};
      motor_status_t status = motor_control_status();
      if (esp_netif_get_ip_info(ap, &address) == ESP_OK &&
          esp_wifi_ap_get_sta_list(&stations) == ESP_OK) {
        ESP_LOGI(TAG,
                 "STATUS AP=ready BOOTCHECK=PASS SSID=%s URL=http://" IPSTR
                 " phones=%d mode=%s upper=%d estop=%d left=%.2f right=%.2f "
                 "timeout=%d",
                 AP_SSID, IP2STR(&address.ip), stations.num,
                 status.mode == MOTOR_MODE_UPPER ? "upper" : "phone",
                 status.upper_online, status.emergency, status.left_output,
                 status.right_output, status.timed_out);
      }
    }
    vTaskDelay(pdMS_TO_TICKS(3000));
  }
}

void app_main(void) {
  // Stop outputs before network startup. GPIO8 power-on twitch remains as
  // accepted by user.
  motor_control_init();
  if (!usb_serial_jtag_is_driver_installed()) {
    usb_serial_jtag_driver_config_t usb = {.tx_buffer_size = 2048,
                                           .rx_buffer_size = 256};
    ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&usb));
  }
  if (!check_stop_logic()) {
    while (true) {
      ESP_LOGE(TAG, "Startup check failed; outputs stopped");
      vTaskDelay(pdMS_TO_TICKS(2000));
    }
  }
  upper_link_init();
  ESP_LOGI(TAG, "C3 LINK v1.1.0-preview default=upper UART1 TX21 RX20 115200; "
                "upper absent means stopped");
  ESP_ERROR_CHECK(nvs_flash_init());
  guard_init();
  ESP_ERROR_CHECK(esp_netif_init());
  ESP_ERROR_CHECK(esp_event_loop_create_default());
  esp_netif_t *ap = esp_netif_create_default_wifi_ap();
  ESP_ERROR_CHECK(ap ? ESP_OK : ESP_ERR_NO_MEM);
  wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
  ESP_ERROR_CHECK(esp_wifi_init(&init));
  ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
  ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID,
                                             wifi_event, NULL));
  wifi_config_t config = {
      .ap =
          {
              .ssid = AP_SSID,
              .ssid_len = sizeof(AP_SSID) - 1,
              .password = AP_PASSWORD,
              .channel = 1,
              .ssid_hidden = 0,
              .beacon_interval = 100,
              .max_connection = 1,
              .authmode = WIFI_AUTH_WPA2_PSK,
              .pmf_cfg = {.required = false},
          },
  };
  // Scan once at startup to distinguish receive/RF failures from AP visibility.
  ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_APSTA));
  ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &config));
  ESP_ERROR_CHECK(
      esp_wifi_set_protocol(WIFI_IF_AP, WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G));
  ESP_ERROR_CHECK(esp_wifi_set_bandwidth(WIFI_IF_AP, WIFI_BW20));
  ESP_ERROR_CHECK(esp_wifi_start());
  // Use a modest output level while diagnosing AP visibility on this board.
  ESP_ERROR_CHECK(esp_wifi_set_max_tx_power(34));
  wifi_scan_config_t scan = {.show_hidden = true};
  esp_err_t scan_result = esp_wifi_scan_start(&scan, true);
  uint16_t nearby = 0;
  if (scan_result == ESP_OK) {
    ESP_ERROR_CHECK(esp_wifi_scan_get_ap_num(&nearby));
    ESP_ERROR_CHECK(esp_wifi_clear_ap_list());
  }
  ESP_LOGI(TAG, "RF_SCAN result=%s nearby_APs=%u", esp_err_to_name(scan_result),
           nearby);
  ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
  wifi_config_t actual = {0};
  uint8_t mac[6];
  int8_t power;
  ESP_ERROR_CHECK(esp_wifi_get_config(WIFI_IF_AP, &actual));
  ESP_ERROR_CHECK(esp_wifi_get_mac(WIFI_IF_AP, mac));
  ESP_ERROR_CHECK(esp_wifi_get_max_tx_power(&power));
  ESP_LOGI(TAG,
           "AP_ACTUAL ssid=%s hidden=%u channel=%u beacon=%u tx_quarter_dBm=%d "
           "MAC=%02x:%02x:%02x:%02x:%02x:%02x",
           actual.ap.ssid, actual.ap.ssid_hidden, actual.ap.channel,
           actual.ap.beacon_interval, power, mac[0], mac[1], mac[2], mac[3],
           mac[4], mac[5]);

  httpd_config_t http = HTTPD_DEFAULT_CONFIG();
  http.stack_size = 6144;
  http.max_open_sockets = 4;
  http.lru_purge_enable = true;
  http.recv_wait_timeout = 2;
  http.send_wait_timeout = 2;
  http.close_fn = close_session;
  httpd_handle_t server = NULL;
  ESP_ERROR_CHECK(httpd_start(&server, &http));
  const httpd_uri_t root = {
      .uri = "/", .method = HTTP_GET, .handler = index_handler};
  const httpd_uri_t status = {
      .uri = "/api/status", .method = HTTP_GET, .handler = status_handler};
  const httpd_uri_t ws = {.uri = "/ws",
                          .method = HTTP_GET,
                          .handler = ws_handler,
                          .is_websocket = true};
  ESP_ERROR_CHECK(httpd_register_uri_handler(server, &root));
  ESP_ERROR_CHECK(httpd_register_uri_handler(server, &status));
  ESP_ERROR_CHECK(httpd_register_uri_handler(server, &ws));
  guard_register_http(server);
  esp_netif_ip_info_t address;
  ESP_ERROR_CHECK(esp_netif_get_ip_info(ap, &address));
  ESP_LOGI(TAG, "AP ready " IPSTR, IP2STR(&address.ip));
  ESP_LOGI(TAG,
           "MOTOR-A=LEFT mirrored forward=GPIO6 reverse=GPIO5; MOTOR-B=RIGHT "
           "forward=GPIO7 reverse=GPIO8; command timeout=350ms");
  ESP_ERROR_CHECK(
      xTaskCreate(diagnostic_task, "car_status", 4096, ap, 1, NULL) == pdPASS
          ? ESP_OK
          : ESP_ERR_NO_MEM);
  range_diag_start_task();
}
