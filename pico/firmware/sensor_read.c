#include "sensor_read.h"
#include "imu.h"
#include <math.h>

void sensor_init(Sensor *sensor) {
  switch (sensor->type) {
    case SENSOR_IMU:
      imu_init((IMU *)sensor->data);
      break;
  }
}

void sensor_update(Sensor *sensor) {
  switch (sensor->type) {
    case SENSOR_IMU:
      imu_read((IMU *)sensor->data);
      break;
  }
}

bool sensor_ok(Sensor *sensor) {
  switch (sensor->type) {
    case SENSOR_IMU:
      return ((IMU *)sensor->data)->valid;
  }
  return false;
}

bool sensor_get_accel(Sensor *sensor, float out[3]) {
  switch (sensor->type) {
    case SENSOR_IMU: {
      IMU *imu = (IMU *)sensor->data;
      out[0] = imu->ax;
      out[1] = imu->ay;
      out[2] = imu->az;
      return true;
    }
  }
  return false;
}

bool sensor_set_reference(Sensor *sensor, const float v[3]) {
  if (v[0] == 0.0f && v[1] == 0.0f && v[2] == 0.0f) return false;
  sensor->ref[0] = v[0];
  sensor->ref[1] = v[1];
  sensor->ref[2] = v[2];
  sensor->has_ref = true;
  return true;
}

float vec3_angle(const float a[3], const float b[3]) {
  float cx = a[1] * b[2] - a[2] * b[1];
  float cy = a[2] * b[0] - a[0] * b[2];
  float cz = a[0] * b[1] - a[1] * b[0];
  float dot = a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  return atan2f(sqrtf(cx * cx + cy * cy + cz * cz), dot);
}

// Tilt of this sensor's gravity vector away from its baseline gravity vector.
// Because it compares the sensor with ITSELF, it doesn't matter which way the
// IMU is mounted or which axis runs along the tentacle.
float read_curvature(Sensor *sensor) {
  if (!sensor->has_ref) return 0.0f;
  float a[3];
  if (!sensor_get_accel(sensor, a)) return 0.0f;
  return vec3_angle(sensor->ref, a);
}

float read_tension(Sensor *sensor) {
  IMU *imu = (IMU *)(sensor->data);

  float mag =
      sqrtf((imu->ax * imu->ax) + (imu->ay * imu->ay) + (imu->az * imu->az));
  return mag * 0.001f;
}
