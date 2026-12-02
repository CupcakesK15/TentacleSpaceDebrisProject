#include "sensor_read.h"
#include <stdbool.h>

#ifndef SENSOR_FUSION_H
#define SENSOR_FUSION_H

float fuse_curvature(Sensor *sensors, int sensor_count);   // total bend, radians
float fuse_tension(Sensor *sensors, int sensor_count);
void fusion_update(Sensor *sensors, int sensor_count);   // read every sensor once
bool fusion_ok(Sensor *sensors, int sensor_count);       // true only if ALL sensors are valid
bool fusion_set_baseline(Sensor *sensors, int sensor_count);

#endif
