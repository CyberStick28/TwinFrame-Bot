#pragma once
#include <stdbool.h>

typedef enum { MOTOR_MODE_UPPER = 0, MOTOR_MODE_PHONE = 1 } motor_mode_t;
#define MOTOR_UPPER_SOURCE 100000

typedef struct {
  int owner;
  float throttle;
  float steer;
  float left_output;
  float right_output;
  bool timed_out;
  unsigned command_age_ms;
  motor_mode_t mode;
  bool emergency;
  bool upper_online;
  bool upper_armed;
} motor_status_t;

void motor_control_init(void);
bool motor_control_submit(int source, bool active, float throttle, float steer);
void motor_control_release(int source);
void motor_control_stop_all(void);
motor_status_t motor_control_status(void);
void motor_control_set_mode(motor_mode_t mode);
void motor_control_emergency_stop(void);
void motor_control_phone_disconnect(void);
void motor_control_upper_seen(bool online);
void motor_control_upper_arm(void);
