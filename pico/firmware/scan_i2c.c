// Finds which GPIO pairs have an MPU-6050 attached, using software (bit-banged) I2C.
//
// Part 1: pin-state report. Shows which pins have a STRONG external pull-up on them.
//         A powered IMU board pulls its SDA/SCL lines up, so you expect ~6 such pins.
// Part 2: tries every ordered pair of candidate pins as (SDA, SCL), probes 0x68 / 0x69.
//
// Lines are only ever pulled low or released (open drain), never driven high.
// GPIO 16-21 are skipped on purpose: they are the motor driver pins.
#include <stdio.h>
#include <stdbool.h>
#include <stdint.h>
#include "pico/stdlib.h"

static const uint8_t cand[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15,
                               22, 26, 27, 28};
#define NC (sizeof(cand) / sizeof(cand[0]))

#define HALF_US 25   // slow on purpose: long wires + weak pull-ups = slow edges

static inline void low(uint p) { gpio_set_dir(p, GPIO_OUT); }  // output value is 0
static inline void rel(uint p) { gpio_set_dir(p, GPIO_IN); }   // released (pulled up)
static inline void dly(void)   { sleep_us(HALF_US); }

static bool probe(uint sda, uint scl, uint8_t addr) {
  rel(sda); rel(scl);
  sleep_us(100);
  if (!gpio_get(scl)) return false;          // clock line must be free

  // A slave stuck mid-byte can hold SDA low. Clock it out (up to 9 pulses).
  for (int i = 0; i < 9 && !gpio_get(sda); i++) {
    low(scl); dly();
    rel(scl); dly();
  }
  if (!gpio_get(sda)) return false;          // still stuck, not a free bus

  // START
  low(sda); dly();
  low(scl); dly();

  // address byte + write bit
  uint8_t b = (uint8_t)(addr << 1);
  for (int i = 7; i >= 0; i--) {
    if ((b >> i) & 1) rel(sda); else low(sda);
    dly();
    rel(scl); dly();
    low(scl); dly();
  }

  // ACK bit: a device pulls SDA low
  rel(sda); dly();
  rel(scl); dly();
  bool ack = !gpio_get(sda);
  low(scl); dly();

  // STOP
  low(sda); dly();
  rel(scl); dly();
  rel(sda); sleep_us(100);
  return ack;
}

static void report_pins(void) {
  printf("\n--- Pin state check ---\n");
  printf("pull-down test: HIGH means something external is pulling the pin up\n");
  printf("pull-up test:   LOW means something external is holding the pin low\n\n");
  for (int i = 0; i < (int)NC; i++) {
    uint p = cand[i];
    gpio_init(p);
    gpio_pull_down(p); sleep_ms(2);
    int pd = gpio_get(p);
    gpio_pull_up(p);   sleep_ms(2);
    int pu = gpio_get(p);
    printf("GP%-2d  pull-down->%s  pull-up->%s%s\n", p,
           pd ? "HIGH" : "low ", pu ? "high" : "LOW ",
           pd ? "   <-- external pull-up (I2C line of a powered board?)" :
           (!pu ? "   <-- held low externally" : ""));
  }
}

int main() {
  stdio_init_all();
  while (!stdio_usb_connected()) sleep_ms(100);
  sleep_ms(500);

  printf("\n=== I2C pin scan ===\n");
  report_pins();

  for (int i = 0; i < (int)NC; i++) {
    gpio_init(cand[i]);          // function SIO, input, output value 0
    gpio_pull_up(cand[i]);
  }

  printf("\n--- I2C scan (0x68 / 0x69) ---\n");
  int found = 0;
  for (int a = 0; a < (int)NC; a++) {
    for (int c = 0; c < (int)NC; c++) {
      if (a == c) continue;
      for (uint8_t addr = 0x68; addr <= 0x69; addr++) {
        if (probe(cand[a], cand[c], addr)) {
          printf("FOUND 0x%02X: SDA=GP%d SCL=GP%d\n", addr, cand[a], cand[c]);
          found++;
        }
      }
    }
  }
  printf("Done. %d device(s) found.\n", found);
  while (1) sleep_ms(1000);
} 
