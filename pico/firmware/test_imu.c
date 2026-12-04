// Standalone IMU bring-up test. Not part of the normal firmware.
// Probes each MPU-6050 (WHO_AM_I), then streams raw accel/gyro over USB serial.
#include <stdio.h>
#include <stdbool.h>
#include <stdint.h>
#include "pico/stdlib.h"
#include "imu.h"

// Same pins as main.c
static IMU imus[] = {
  {.sda = 2, .scl = 11, .i2c_addr = 0x68},
  {.sda = 3, .scl = 12, .i2c_addr = 0x68},
  {.sda = 4, .scl = 10, .i2c_addr = 0x68},
};
#define N_IMUS (sizeof(imus) / sizeof(imus[0]))

int main() {
  stdio_init_all();
  while (!stdio_usb_connected()) sleep_ms(100);   // wait for a terminal to attach
  sleep_ms(500);

  printf("\n=== IMU test ===\n");
  bool alive[N_IMUS];

  for (int i = 0; i < (int)N_IMUS; i++) {
    imu_init(&imus[i]);
    sleep_ms(50);
    uint8_t id = 0;
    alive[i] = imu_probe(&imus[i], &id);
    if (alive[i])
      printf("IMU %d (SDA=GP%d SCL=GP%d): OK, WHO_AM_I=0x%02X\n", i,
             imus[i].sda, imus[i].scl, id);
    else
      printf("IMU %d (SDA=GP%d SCL=GP%d): NO RESPONSE\n", i,
             imus[i].sda, imus[i].scl);
  }

  printf("\nRaw counts (default +/-2g: 1g = 16384; +/-250dps: 131 per dps)\n");
  while (1) {
    for (int i = 0; i < (int)N_IMUS; i++) {
      if (!alive[i]) continue;
      imu_read(&imus[i]);
      printf("IMU%d a=[%6.0f %6.0f %6.0f] g=[%6.0f %6.0f %6.0f] reinits=%lu fails=%lu glitches=%lu\n", i,
             imus[i].ax, imus[i].ay, imus[i].az,
             imus[i].gx, imus[i].gy, imus[i].gz,
             (unsigned long)imus[i].reinit_count,
             (unsigned long)imus[i].fail_count,
             (unsigned long)imus[i].glitch_count);
    }
    printf("\n");
    sleep_ms(200);
  }
}
