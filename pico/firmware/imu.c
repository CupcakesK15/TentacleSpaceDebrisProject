#include "imu.h"
#include "pico/stdlib.h"
#include <stdbool.h>
#include <stdint.h>
#include <math.h>

// MPU6050
#define MPU6050_PWR_MGMT_1   0x6B
#define MPU6050_CONFIG       0x1A
#define MPU6050_ACCEL_XOUT_H 0x3B
#define MPU6050_WHO_AM_I     0x75

// Software I2C. Half a clock period in microseconds: 25 -> roughly 20 kHz.
// Lower it (e.g. 5) for faster reads once everything works.
#define HALF_US 25

// Open-drain emulation: a line is either pulled low (output, value 0) or
// released (input), and the pull-ups take it high. gpio_init() leaves the
// output value at 0, so only the direction ever changes.
static inline void sda_lo(IMU *m)  { gpio_set_dir(m->sda, GPIO_OUT); }
static inline void sda_rel(IMU *m) { gpio_set_dir(m->sda, GPIO_IN); }
static inline void scl_lo(IMU *m)  { gpio_set_dir(m->scl, GPIO_OUT); }
static inline void dly(void)       { sleep_us(HALF_US); }

// Release SCL and wait (briefly) in case a device holds it low.
static void scl_up(IMU *m) {
  gpio_set_dir(m->scl, GPIO_IN);
  for (int i = 0; i < 100 && !gpio_get(m->scl); i++) sleep_us(10);
}

static void i2c_start(IMU *m) {      // also works as a repeated start
  sda_rel(m);
  scl_up(m);
  dly();
  sda_lo(m);
  dly();
  scl_lo(m);
  dly();
}

static void i2c_stop(IMU *m) {
  sda_lo(m);
  dly();
  scl_up(m);
  dly();
  sda_rel(m);
  dly();
}

static bool i2c_write_byte(IMU *m, uint8_t b) {
  for (int i = 7; i >= 0; i--) {
    if ((b >> i) & 1) sda_rel(m); else sda_lo(m);
    dly();
    scl_up(m);
    dly();
    scl_lo(m);
    dly();
  }
  sda_rel(m);                        // let the device drive the ACK bit
  dly();
  scl_up(m);
  dly();
  bool ack = !gpio_get(m->sda);
  scl_lo(m);
  dly();
  return ack;
}

static uint8_t i2c_read_byte(IMU *m, bool ack) {
  uint8_t v = 0;
  sda_rel(m);
  for (int i = 0; i < 8; i++) {
    dly();
    scl_up(m);
    dly();
    v = (uint8_t)((v << 1) | (gpio_get(m->sda) ? 1 : 0));
    scl_lo(m);
  }
  if (ack) sda_lo(m); else sda_rel(m);   // ACK = keep reading, NACK = last byte
  dly();
  scl_up(m);
  dly();
  scl_lo(m);
  dly();
  sda_rel(m);
  return v;
}

static bool write_reg(IMU *m, uint8_t reg, uint8_t val) {
  i2c_start(m);
  bool ok = i2c_write_byte(m, (uint8_t)(m->i2c_addr << 1)) &&
            i2c_write_byte(m, reg) &&
            i2c_write_byte(m, val);
  i2c_stop(m);
  return ok;
}

// Read `len` bytes starting at `reg`. Returns false (buffer untouched) on NACK.
static bool read_regs(IMU *m, uint8_t reg, uint8_t *buf, int len) {
  i2c_start(m);
  if (!i2c_write_byte(m, (uint8_t)(m->i2c_addr << 1)) ||
      !i2c_write_byte(m, reg)) {
    i2c_stop(m);
    return false;
  }
  i2c_start(m);                      // repeated start
  if (!i2c_write_byte(m, (uint8_t)((m->i2c_addr << 1) | 1))) {
    i2c_stop(m);
    return false;
  }
  for (int i = 0; i < len; i++) buf[i] = i2c_read_byte(m, i < len - 1);
  i2c_stop(m);
  return true;
}

void imu_init(IMU *imu) {
  gpio_init(imu->sda);               // input, output value 0
  gpio_init(imu->scl);
  gpio_pull_up(imu->sda);            // the IMU boards have their own pull-ups too
  gpio_pull_up(imu->scl);
  sleep_us(100);

  // If an IMU was left holding SDA low mid-byte, clock it out.
  for (int i = 0; i < 9 && !gpio_get(imu->sda); i++) {
    scl_lo(imu);
    dly();
    scl_up(imu);
    dly();
  }

  write_reg(imu, MPU6050_PWR_MGMT_1, 0x00);   // wake up MPU6050
  sleep_ms(10);
  // Hardware low-pass filter (DLPF_CFG = 4: about 21 Hz). The MPU6050 samples
  // internally at 1 kHz, so this averages out motor/structure vibration instead
  // of our slow 8 ms I2C reads aliasing it into noisy tilt readings.
  write_reg(imu, MPU6050_CONFIG, 0x04);
}

bool imu_probe(IMU *imu, uint8_t *who_am_i) {
  uint8_t id = 0;
  if (!read_regs(imu, MPU6050_WHO_AM_I, &id, 1)) return false;
  if (who_am_i) *who_am_i = id;
  return true;
}

static void note_fail(IMU *m) {
  m->fail_count++;
  if (m->consec_fails < 255) m->consec_fails++;
  if (m->consec_fails >= IMU_FAIL_LIMIT) m->valid = false;
}

// ---- Sanity checks on a read that arrived without a bus error --------------
// Software I2C over long wires next to motor drivers occasionally delivers a
// read that ACKs fine but contains wrong bytes. That shows up as a one-sample
// jump of tens of degrees, which the tentacle can't physically do.
#define ACCEL_MAG_MIN    8000.0f    // counts; gravity alone is about 16000-19000
#define ACCEL_MAG_MAX    40000.0f
#define JUMP_BASE_RAD    0.10f      // a new reading may differ from the last accepted one
#define JUMP_RATE_RAD_S  5.0f       // by this plus rate * seconds since that read
#define GLITCH_ACCEPT_AFTER 3       // this many jumps in a row: the tentacle really moved

static float angle3(const float a[3], const float b[3]) {
  float cx = a[1] * b[2] - a[2] * b[1];
  float cy = a[2] * b[0] - a[0] * b[2];
  float cz = a[0] * b[1] - a[1] * b[0];
  float dot = a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  return atan2f(sqrtf(cx * cx + cy * cy + cz * cz), dot);
}

// Judges one 14-byte burst. On failure or rejection the previous values are
// kept (never garbage), and the reason is counted so callers can see it.
static bool ingest(IMU *imu, const uint8_t data[14], uint32_t now_us) {
  // An awake MPU6050 can never return all zeros (gravity alone makes the
  // accel non-zero). All zeros means it reset and is asleep (e.g. a power
  // glitch), or SDA is stuck low. Re-wake / recover it and keep the previous
  // values.
  bool all_zero = true;
  for (int i = 0; i < 14; i++) {
    if (data[i]) { all_zero = false; break; }
  }
  if (all_zero) {
    imu->reinit_count++;
    note_fail(imu);
    imu_init(imu);
    return false;
  }

  float a[3] = {(float)(int16_t)(data[0] << 8 | data[1]),
                (float)(int16_t)(data[2] << 8 | data[3]),
                (float)(int16_t)(data[4] << 8 | data[5])};

  // Gravity has a known size. A burst with the wrong size has wrong bytes in it.
  float mag = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
  if (mag < ACCEL_MAG_MIN || mag > ACCEL_MAG_MAX) {
    note_fail(imu);
    return false;
  }

  // Right size but a direction that changed more than the tentacle can move.
  if (imu->has_last) {
    float prev[3] = {imu->ax, imu->ay, imu->az};
    float secs = (float)(uint32_t)(now_us - imu->last_us) * 1e-6f;
    float allowed = JUMP_BASE_RAD + JUMP_RATE_RAD_S * secs;
    if (angle3(prev, a) > allowed) {
      imu->glitch_count++;
      if (imu->consec_glitch < 255) imu->consec_glitch++;
      if (imu->consec_glitch < GLITCH_ACCEPT_AFTER) return false;   // not a bus failure
      // several in a row: believe it
    }
  }
  imu->consec_glitch = 0;

  imu->ax = a[0];
  imu->ay = a[1];
  imu->az = a[2];

  // gyro (data[6..7] is temperature)
  imu->gx = (int16_t)(data[8] << 8 | data[9]);
  imu->gy = (int16_t)(data[10] << 8 | data[11]);
  imu->gz = (int16_t)(data[12] << 8 | data[13]);

  imu->last_us = now_us;
  imu->has_last = true;
  imu->consec_fails = 0;
  imu->valid = true;
  return true;
}

bool imu_read(IMU *imu) {
  uint8_t data[14];
  if (!read_regs(imu, MPU6050_ACCEL_XOUT_H, data, 14)) {
    note_fail(imu);
    return false;
  }
  return ingest(imu, data, time_us_32());
}
