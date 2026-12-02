// Standalone curvature bring-up test. Not part of the normal firmware.
// Motors are never touched, so it is safe to bend the tentacle by hand.
//
// 1. Hold the tentacle still and uncurled while it takes the baseline.
// 2. Bend it by hand. Each IMU's tilt and the fused curvature stream at 10 Hz.
// 3. Type 'b' + Enter at any time to re-take the baseline.
#include <stdio.h>
#include <stdbool.h>
#include "pico/stdlib.h"
#include "sensor_read.h"
#include "sensor_fusion.h"

// Same pins as main.c
static IMU imu1 = {.sda = 2, .scl = 11, .i2c_addr = 0x68};
static IMU imu2 = {.sda = 3, .scl = 12, .i2c_addr = 0x68};
static Sensor sensors[] = {
  {SENSOR_IMU, &imu1},
  {SENSOR_IMU, &imu2},
};
#define N_SENSORS ((int)(sizeof(sensors) / sizeof(sensors[0])))
#define RAD2DEG 57.29578f

static void take_baseline(void) {
  printf("\nBaseline in 3 s: hold the tentacle still and uncurled...\n");
  sleep_ms(3000);
  if (fusion_set_baseline(sensors, N_SENSORS))
    printf("Baseline OK.\n\n");
  else
    printf("Baseline FAILED: an IMU isn't responding, or the tentacle moved.\n\n");
}

int main() {
  stdio_init_all();
  while (!stdio_usb_connected()) sleep_ms(100);
  sleep_ms(500);

  printf("\n=== Curvature test ===\n");
  for (int i = 0; i < N_SENSORS; i++) sensor_init(&sensors[i]);
  take_baseline();

  while (1) {
    int c = getchar_timeout_us(0);
    if (c == 'b' || c == 'B') take_baseline();

    fusion_update(sensors, N_SENSORS);
    for (int i = 0; i < N_SENSORS; i++) {
      printf("IMU%d %6.2f deg %s | ", i, read_curvature(&sensors[i]) * RAD2DEG,
             sensor_ok(&sensors[i]) ? "ok " : "BAD");
    }
    float f = fuse_curvature(sensors, N_SENSORS);
    printf("fused %6.2f deg (%.3f rad)\n", f * RAD2DEG, f);
    sleep_ms(100);
  }
}
