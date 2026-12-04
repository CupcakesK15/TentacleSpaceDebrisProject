#include "sensor_fusion.h"
#include "pico/stdlib.h"
#include <math.h>

#define MAX_SENSORS 8
#define BASELINE_SAMPLES 20
// A baseline sample further than this from the median counts as "moving"; more
// than a quarter of the samples like that fails the baseline.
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

// Median of n values (n small; insertion sort on a scratch copy).
static float median(const float *v, int n) {
  float t[BASELINE_SAMPLES];
  for (int i = 0; i < n; i++) {
    float x = v[i];
    int j = i;
    while (j > 0 && t[j - 1] > x) { t[j] = t[j - 1]; j--; }
    t[j] = x;
  }
  return (n % 2) ? t[n / 2] : 0.5f * (t[n / 2 - 1] + t[n / 2]);
}

// Captures the reference pose. Tentacle must be still and uncurled.
// The reference is the per-axis MEDIAN of the samples, so a few bad reads can't
// skew it. Returns false and changes nothing if an IMU is failing or the
// tentacle moved.
bool fusion_set_baseline(Sensor *s, int n) {
  if (n <= 0 || n > MAX_SENSORS) return false;

  static float samp[MAX_SENSORS][3][BASELINE_SAMPLES];
  float t = 0.0f;

  for (int k = 0; k < BASELINE_SAMPLES; k++) {
    fusion_update(s, n);
    t += raw_tension(s, n);
    for (int i = 0; i < n; i++) {
      float a[3];
      sensor_get_accel(&s[i], a);
      for (int j = 0; j < 3; j++) samp[i][j][k] = a[j];
    }
    sleep_ms(10);
  }
  if (!fusion_ok(s, n)) return false;

  float ref[MAX_SENSORS][3];
  for (int i = 0; i < n; i++) {
    for (int j = 0; j < 3; j++) ref[i][j] = median(samp[i][j], BASELINE_SAMPLES);
    // Too many samples away from the median means the tentacle was moving.
    int off = 0;
    for (int k = 0; k < BASELINE_SAMPLES; k++) {
      float a[3] = {samp[i][0][k], samp[i][1][k], samp[i][2][k]};
      if (vec3_angle(ref[i], a) > BASELINE_MAX_DRIFT_RAD) off++;
    }
    if (off > BASELINE_SAMPLES / 4) return false;
  }
  for (int i = 0; i < n; i++) {
    if (!sensor_set_reference(&s[i], ref[i])) return false;
  }
  tension_offset = t / BASELINE_SAMPLES;
  return true;
}
