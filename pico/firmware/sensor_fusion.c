#include "sensor_fusion.h"
#include "pico/stdlib.h"
#include <math.h>

#define MAX_SENSORS 8
#define BASELINE_SAMPLES 20
// If the first or last baseline sample differs from the average by more than
// this, the tentacle was moving while we captured the reference.
#define BASELINE_MAX_DRIFT_RAD 0.05f   // about 3 degrees

static float tension_offset = 0.0f;

static float raw_tension(Sensor *s, int n) {
  float sum = 0.0f;
  for (int i = 0; i < n; i++) sum += read_tension(&s[i]);
  return sum / n;
}

void fusion_update(Sensor *s, int n) {
  for (int i = 0; i < n; i++) sensor_update(&s[i]);
}

// All-or-nothing on purpose: fusing a different subset of sensors than the
// baseline used would shift the result, so one bad sensor invalidates the lot.
bool fusion_ok(Sensor *s, int n) {
  if (n <= 0) return false;
  for (int i = 0; i < n; i++) if (!sensor_ok(&s[i])) return false;
  return true;
}

// Curvature = total bend angle in radians (0 = baseline pose). Each IMU reports
// its own tilt from baseline; with the base fixed, the sensor furthest along
// the tentacle has accumulated the most bend, so the largest tilt is the total.
float fuse_curvature(Sensor *s, int n) {
  float best = 0.0f;
  for (int i = 0; i < n; i++) {
    float c = read_curvature(&s[i]);
    if (c > best) best = c;
  }
  return best;
}

float fuse_tension(Sensor *s, int n) { return raw_tension(s, n) - tension_offset; }

// Captures the reference pose. Tentacle must be still and uncurled.
// Returns false and changes nothing if an IMU is failing or the tentacle moved.
bool fusion_set_baseline(Sensor *s, int n) {
  if (n <= 0 || n > MAX_SENSORS) return false;

  float sum[MAX_SENSORS][3] = {{0}};
  float first[MAX_SENSORS][3] = {{0}};
  float last[MAX_SENSORS][3] = {{0}};
  float t = 0.0f;

  for (int k = 0; k < BASELINE_SAMPLES; k++) {
    fusion_update(s, n);
    t += raw_tension(s, n);
    for (int i = 0; i < n; i++) {
      float a[3];
      sensor_get_accel(&s[i], a);
      for (int j = 0; j < 3; j++) {
        sum[i][j] += a[j];
        if (k == 0) first[i][j] = a[j];
        last[i][j] = a[j];
      }
    }
    sleep_ms(10);
  }
  if (!fusion_ok(s, n)) return false;

  for (int i = 0; i < n; i++) {
    // The sum points the same way as the mean, and the angle ignores length.
    if (vec3_angle(sum[i], first[i]) > BASELINE_MAX_DRIFT_RAD) return false;
    if (vec3_angle(sum[i], last[i]) > BASELINE_MAX_DRIFT_RAD) return false;
  }
  for (int i = 0; i < n; i++) {
    if (!sensor_set_reference(&s[i], sum[i])) return false;
  }
  tension_offset = t / BASELINE_SAMPLES;
  return true;
}
