#include <stdint.h>
#include <stdbool.h>
#include "imu.h"

#ifndef SENSOR_READ_H
#define SENSOR_READ_H

typedef enum {
    SENSOR_IMU
} SensorType;

typedef struct {
    SensorType type;
    void *data; //points to sensor specific struct
    // Resting gravity vector captured at baseline (same raw units as the IMU's
    // accel, sensor frame). Tilt is measured against this. Zero-initialised in
    // main.c, so has_ref starts false.
    float ref[3];
    bool has_ref;
} Sensor;


void sensor_init(Sensor *sensor);

// One bus read per sensor per control cycle. Everything below only uses the
// values cached by the last sensor_update() and does NOT touch the bus.
void sensor_update(Sensor *sensor);
bool sensor_ok(Sensor *sensor);                          // false if reads are failing
bool sensor_get_accel(Sensor *sensor, float out[3]);     // cached accel vector
bool sensor_set_reference(Sensor *sensor, const float v[3]);  // false if v is zero

// Angle between two vectors in radians, 0..pi. Uses atan2(|a x b|, a . b), so
// it is accurate for tiny angles (acos is not) and ignores vector length.
float vec3_angle(const float a[3], const float b[3]);

// Tilt away from the baseline pose, in radians (always >= 0). 0 if no baseline yet.
float read_curvature(Sensor *sensor);
float read_tension(Sensor *sensor);   // still a placeholder

#endif
