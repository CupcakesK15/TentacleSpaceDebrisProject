#include <stdbool.h>
#include "motor_control.h"
#include "sensor_read.h"

#ifndef TENTACLE_CONTROL_H
#define TENTACLE_CONTROL_H

typedef enum { TC_IDLE, TC_MOVING, TC_DONE, TC_TIMEOUT, TC_FAULT, TC_STALL } TcStatus;

void tc_set_direction(float dir_deg, int motor_count);   // bend direction for the next move
void tc_start_move(float target, uint32_t timeout_ms);
bool tc_start_pull(float spool_revs, float dir_deg, int motor_count, uint32_t timeout_ms);   // string-travel move
bool tc_start_goto(const float *spool_turns, int motor_count, uint32_t timeout_ms);         // explicit per-motor positions
void tc_start_home(int motor_count, uint32_t timeout_ms);                                   // all strings back to 0
void tc_zero(Motor *motors, int motor_count);                                               // current positions = home
void tc_manual(Motor *motors, int motor_count, int index, int speed);
void tc_stop(Motor *motors, int motor_count);
void tc_heartbeat(void);
void tc_update(Motor *motors, int motor_count, Sensor *sensors, int sensor_count);
bool tc_tune(const char *name, float value);   // RELEASE 0..1, MAXSPEED 5..100, GAIN 20..1000, MAXPULL 0.05..3
TcStatus tc_status(void);
const char *tc_status_str(void);

#endif
