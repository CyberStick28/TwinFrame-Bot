#pragma once
#include "esp_http_server.h"
#include "guard_link.h"
#include <stdbool.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
void guard_init(void);
void guard_transport_fault(void);
guard_link_snapshot_t guard_link_snapshot(void);
void guard_sample(unsigned side, bool valid, unsigned mm);
bool guard_filter(float *left, float *right, float *pwm_cap);
void guard_register_http(httpd_handle_t server);
void guard_log_status(void);
bool guard_apply_form(const char *body);
#ifdef __cplusplus
}
#endif
