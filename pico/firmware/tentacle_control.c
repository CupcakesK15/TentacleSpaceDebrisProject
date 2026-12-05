#include "tentacle_control.h"
#include "sensor_fusion.h"
#include "pico/stdlib.h"
#include <math.h>
#include <stdbool.h>
#include <string.h>

#define MAX_MOTORS 8

#define TOLERANCE 0.02f   // about 1 degree; the sensor noise is a few degrees per reading

// Tunable at run time with the TUNE command (no reflash); see tc_tune().
static float gain = 200.0f;
static int max_speed = 15;        // bring-up value (slow enough to react to); raise once things behave
// Largest PULL (in spool turns) that will be accepted. Deliberately small: raise it
// on purpose with TUNE MAXPULL once the strings, spools and mounts are proven.
static float max_pull_revs = 0.25f;
// How much the strings on the far side of a bend are let out, as a fraction of
// the geometrically exact amount. 1 = exact (tentacle keeps its length). 0 = they
// are not let out at all; only the strings on the bending side pull.
// DEFAULT 0: letting a string out is the risky direction. If a motor's polarity is
// wrong, or the string goes slack and winds backwards onto the spool, the "release"
// becomes a hard pull. Raise it (TUNE RELEASE) only after every motor's direction
// has been checked.
static float release_frac = 0.0f;
#define MANUAL_TIMEOUT_MS 2000
#define HEARTBEAT_TIMEOUT_MS 1000

// String-travel moves (PULL / HOME): no sensors involved, so they still work
// when the IMUs can't see the part of the tentacle that is bending.
#define MAX_PULL_MS     8000
#define PULL_KP         0.025f  // speed percent per microstep still to go (30% at about 1200 steps = 0.4 turn)
#define PULL_TOL_STEPS  20.0f   // done when every motor is within this (about 0.006 spool turn)

// Move guards. The curvature reading is an unsigned angle, so the loop can't
// tell "past the target on the other side" from "still short of it", and it is
// noisy (a couple of degrees per reading on the hanging rig). These stop a move
// that is no longer getting closer instead of running to timeout. The error is
// smoothed heavily, and nothing is judged until the smoothing has settled.
#define MAX_MOVE_MS     4000    // hard cap on any one move, whatever the caller asks
#define GUARD_DELAY_MS  400     // let the smoothed error settle before judging the move
#define ERR_ALPHA       0.2f    // smoothing: lower = steadier but lags the real motion (overshoot)
#define NO_PROGRESS_MS  2000    // stop if the error hasn't improved by PROGRESS_RAD in this long
#define PROGRESS_RAD    0.01f   // about 0.6 degrees
#define OVERSHOOT_RAD   0.06f   // stop if the smoothed error grows this far above its best (about 3.4 degrees)
#define SETTLED_RAD     0.04f   // a no-progress stop this close to the target counts as DONE
// Near zero the unsigned reading has a noise floor (pure noise averages about
// 0.044 rad on the hanging rig), so "straight" can't be seen more precisely
// than this. Targets below it (retract) finish once the smoothed reading is
// under it, instead of pushing on through zero. Lower it as the noise improves.
#define ZERO_BAND_RAD   0.06f   // about 3.4 degrees

typedef enum { MODE_IDLE, MODE_MOVE, MODE_MANUAL, MODE_PULL } Mode;

static Mode mode = MODE_IDLE;
static TcStatus status = TC_IDLE;
static float target = 0.0f;
static absolute_time_t deadline, next_step, hb_deadline;
static bool hb_armed = false;
static float pull_target[MAX_MOTORS];
static float best_err, curv_filt;
static bool err_init, guard_armed;
static absolute_time_t guard_start;
static absolute_time_t progress_deadline;

// Per-motor share of the commanded speed. Motors sit evenly around the
// tentacle, motor i at angle 360*i/n degrees (clockwise). To bend toward
// direction d, the string on that side shortens and the opposite side must
// lengthen, in proportion to cos(d - motor angle). The shares always sum to
// zero for evenly spaced motors, so the tentacle bends without shortening.
// Scaled so the biggest share is +-1. dir 0 / 120 / 240 = toward motor 0 / 1 / 2.
static float weight[MAX_MOTORS];
static bool weight_valid = false;

void tc_set_direction(float dir_deg, int n) {
  if (n > MAX_MOTORS) n = MAX_MOTORS;
  float peak = 0.0f;
  for (int i = 0; i < n; i++) {
    float ang = (dir_deg - 360.0f * (float)i / (float)n) * 0.01745329252f;
    weight[i] = cosf(ang);
    if (fabsf(weight[i]) > peak) peak = fabsf(weight[i]);
  }
  for (int i = 0; i < n; i++) weight[i] = (peak > 1e-3f) ? weight[i] / peak : 1.0f;
  weight_valid = true;
}

static int clamp_speed(float s) {
  if (s > max_speed) return max_speed;
  if (s < -max_speed) return -max_speed;
  return (int)roundf(s);
}

static void stop_all(Motor *motors, int n) {
  for (int i = 0; i < n; i++) motor_stop(&motors[i]);
}

void tc_start_move(float t, uint32_t timeout_ms) {
  if (timeout_ms > MAX_MOVE_MS) timeout_ms = MAX_MOVE_MS;
  best_err = 1e9f;
  err_init = false;
  guard_armed = false;
  guard_start = make_timeout_time_ms(GUARD_DELAY_MS);
  target = t;
  deadline = make_timeout_time_ms(timeout_ms);
  next_step = get_absolute_time();
  mode = MODE_MOVE;
  status = TC_MOVING;
}

static void begin_pull(uint32_t timeout_ms) {
  if (timeout_ms > MAX_PULL_MS) timeout_ms = MAX_PULL_MS;
  deadline = make_timeout_time_ms(timeout_ms);
  mode = MODE_PULL;
  status = TC_MOVING;
}

// Go to an absolute string position: `revs` spool turns of pull on the bending
// side (and the far-side shares per tc_set_direction / RELEASE), measured from
// the last ZERO. Same pattern as curl, but in string travel instead of angle.
bool tc_start_pull(float revs, float dir_deg, int n, uint32_t timeout_ms) {
  if (fabsf(revs) > max_pull_revs) return false;
  if (n > MAX_MOTORS) n = MAX_MOTORS;
  tc_set_direction(dir_deg, n);
  for (int i = 0; i < n; i++) {
    float w = weight[i] < 0.0f ? weight[i] * release_frac : weight[i];
    pull_target[i] = revs * (float)MOTOR_STEPS_PER_SPOOL_REV * w;
  }
  begin_pull(timeout_ms);
  return true;
}

// Go to explicit per-motor string positions, in spool turns (+ = pulled in, - = let out),
// measured from the last ZERO. Each motor is limited to +-max_pull_revs.
bool tc_start_goto(const float *turns, int n, uint32_t timeout_ms) {
  if (n > MAX_MOTORS) n = MAX_MOTORS;
  for (int i = 0; i < n; i++) if (fabsf(turns[i]) > max_pull_revs) return false;
  for (int i = 0; i < n; i++) pull_target[i] = turns[i] * (float)MOTOR_STEPS_PER_SPOOL_REV;
  begin_pull(timeout_ms);
  return true;
}

void tc_start_home(int n, uint32_t timeout_ms) {
  for (int i = 0; i < n && i < MAX_MOTORS; i++) pull_target[i] = 0.0f;
  begin_pull(timeout_ms);
}

// Declare the current string positions to be home (strings snug, tentacle straight).
void tc_zero(Motor *motors, int n) {
  stop_all(motors, n);
  mode = MODE_IDLE;
  status = TC_IDLE;
  for (int i = 0; i < n; i++) motors[i].pos = 0.0f;
}

void tc_manual(Motor *motors, int n, int index, int speed) {
  if (index < 0 || index >= n) return;
  mode = MODE_MANUAL;
  status = TC_IDLE;
  deadline = make_timeout_time_ms(MANUAL_TIMEOUT_MS);
  motor_set_speed(&motors[index], clamp_speed(speed));
}

void tc_stop(Motor *motors, int n) {
  stop_all(motors, n);
  mode = MODE_IDLE;
  status = TC_IDLE;
}

void tc_heartbeat(void) {
  hb_armed = true;  // watchdog only starts after the first heartbeat
  hb_deadline = make_timeout_time_ms(HEARTBEAT_TIMEOUT_MS);
}

void tc_update(Motor *motors, int n, Sensor *sensors, int sensor_count) {
  if (mode == MODE_IDLE) return;

  // Pi went quiet: stop and flag it
  if (hb_armed && time_reached(hb_deadline)) {
    tc_stop(motors, n);
    status = TC_TIMEOUT;
    return;
  }

  if (mode == MODE_MANUAL) {
    if (time_reached(deadline)) tc_stop(motors, n);
    return;
  }

  if (mode == MODE_PULL) {
    if (time_reached(deadline)) {
      stop_all(motors, n);
      mode = MODE_IDLE;
      status = TC_TIMEOUT;
      return;
    }
    float rem[MAX_MOTORS], peak = 0.0f;
    int m = n < MAX_MOTORS ? n : MAX_MOTORS;
    for (int i = 0; i < m; i++) {
      motor_track(&motors[i]);
      rem[i] = pull_target[i] - motors[i].pos;
      if (fabsf(rem[i]) > peak) peak = fabsf(rem[i]);
    }
    if (peak < PULL_TOL_STEPS) {
      stop_all(motors, n);
      mode = MODE_IDLE;
      status = TC_DONE;
      return;
    }
    // Every motor's speed is proportional to its own distance still to go, scaled
    // so the fastest one is at most max_speed: they all arrive together.
    float scale = (peak * PULL_KP > (float)max_speed) ? (float)max_speed / (peak * PULL_KP) : 1.0f;
    for (int i = 0; i < m; i++) {
      int s = (int)roundf(rem[i] * PULL_KP * scale);
      if (s == 0 && fabsf(rem[i]) > PULL_TOL_STEPS) s = rem[i] > 0.0f ? 1 : -1;
      motor_set_speed(&motors[i], s);
    }
    return;
  }

  // MODE_MOVE
  if (time_reached(deadline)) {
    stop_all(motors, n);
    mode = MODE_IDLE;
    status = TC_TIMEOUT;
    return;
  }
  if (!time_reached(next_step)) return;
  next_step = make_timeout_time_ms(10);

  fusion_update(sensors, sensor_count);        // one read per sensor per cycle
  if (!fusion_ok(sensors, sensor_count)) {     // don't drive blind on a dead IMU
    stop_all(motors, n);
    mode = MODE_IDLE;
    status = TC_FAULT;
    return;
  }
  // Smooth the (signed) curvature so one noisy reading can't trip the guards or
  // jitter the motors. Smooth first, take the absolute value after: the absolute
  // value of pure noise never averages out to zero.
  float curv = fuse_curvature(sensors, sensor_count);
  curv_filt = err_init ? curv_filt + ERR_ALPHA * (curv - curv_filt) : curv;
  err_init = true;
  float error = target - curv_filt;
  float err_abs = fabsf(error);

  if (!guard_armed && time_reached(guard_start)) {   // smoothing has settled: start judging
    guard_armed = true;
    best_err = err_abs;
    progress_deadline = make_timeout_time_ms(NO_PROGRESS_MS);
  }
  if (guard_armed) {
    float done_tol = (target < ZERO_BAND_RAD) ? ZERO_BAND_RAD : TOLERANCE;
    if (err_abs < done_tol) {
      stop_all(motors, n);
      mode = MODE_IDLE;
      status = TC_DONE;
      return;
    }
    if (err_abs < best_err - PROGRESS_RAD) {          // getting closer: reset the clock
      best_err = err_abs;
      progress_deadline = make_timeout_time_ms(NO_PROGRESS_MS);
    } else if (err_abs > best_err + OVERSHOOT_RAD) {  // moving away (past the target, or wrong way)
      stop_all(motors, n);
      mode = MODE_IDLE;
      status = TC_STALL;
      return;
    } else if (time_reached(progress_deadline)) {     // stuck (blocked, slipping, settled short)
      stop_all(motors, n);
      mode = MODE_IDLE;
      status = (err_abs < SETTLED_RAD) ? TC_DONE : TC_STALL;
      return;
    }
  }
  if (!weight_valid) tc_set_direction(0.0f, n);
  // Limit the common command FIRST. Each share is at most 1 (see tc_set_direction),
  // so no motor can exceed max_speed, and the ratios between motors survive when
  // the command saturates. (Clamping each motor after weighting flattened them.)
  float speed = error * gain;
  if (speed > (float)max_speed) speed = (float)max_speed;
  else if (speed < -(float)max_speed) speed = -(float)max_speed;
  for (int i = 0; i < n && i < MAX_MOTORS; i++) {
    // Scale the "far side" shares, not the velocities, so a retract undoes
    // exactly what the curl did.
    float w = weight[i] < 0.0f ? weight[i] * release_frac : weight[i];
    motor_set_speed(&motors[i], clamp_speed(speed * w));
  }
}

bool tc_tune(const char *name, float v) {
  if (strcmp(name, "RELEASE") == 0 && v >= 0.0f && v <= 1.0f)   { release_frac = v; return true; }
  if (strcmp(name, "MAXSPEED") == 0 && v >= 5.0f && v <= 100.0f) { max_speed = (int)v; return true; }
  if (strcmp(name, "GAIN") == 0 && v >= 20.0f && v <= 1000.0f)   { gain = v; return true; }
  if (strcmp(name, "MAXPULL") == 0 && v >= 0.05f && v <= 3.0f)   { max_pull_revs = v; return true; }
  return false;
}

TcStatus tc_status(void) { return status; }

const char *tc_status_str(void) {
  switch (status) {
    case TC_MOVING:  return "MOVING";
    case TC_DONE:    return "DONE";
    case TC_TIMEOUT: return "TIMEOUT";
    case TC_FAULT:   return "FAULT";
    case TC_STALL:   return "STALL";
    default:         return "IDLE";
  }
}
