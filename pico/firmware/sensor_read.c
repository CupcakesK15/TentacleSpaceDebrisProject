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

float read_curvature(Sensor *sensor) {
  IMU *imu = (IMU *)(sensor->data);

  //compute curvature from IMU orientation
  return imu->gx * 0.001f; //placeholder
}

float read_tension(Sensor *sensor) {
  IMU *imu = (IMU *)(sensor->data);

  float mag =
      sqrtf((imu->ax * imu->ax) + (imu->ay * imu->ay) + (imu->az * imu->az));
  return mag * 0.001f;
}
