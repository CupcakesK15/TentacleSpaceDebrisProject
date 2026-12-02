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
} Sensor;


void sensor_init(Sensor *sensor);
// One bus read per sensor per control cycle. read_curvature / read_tension
// only use the values cached by the last sensor_update() (they do NOT touch
// the bus), so calling both costs nothing extra.
void sensor_update(Sensor *sensor);
bool sensor_ok(Sensor *sensor);        // false if reads are failing
float read_curvature(Sensor *sensor);
float read_tension(Sensor *sensor);

#endif
