#ifndef IMU_H
#define IMU_H

#include <stdint.h>
#include <stdbool.h>

// MPU-6050 on software (bit-banged) I2C: any two GPIOs work, one pair per IMU.
typedef struct {
  uint8_t sda;        // GPIO number of this IMU's SDA
  uint8_t scl;        // GPIO number of this IMU's SCL
  uint8_t i2c_addr;   // 0x68 (AD0 low) or 0x69 (AD0 high)
  //raw MPU6050 readings stored in these
  float ax, ay, az;
  float gx, gy, gz;
  uint32_t reinit_count;   // times an all-zero read forced a re-wake
} IMU;

void imu_init(IMU *imu);
bool imu_probe(IMU *imu, uint8_t *who_am_i);   // true if the IMU ACKs; reads WHO_AM_I
void imu_read(IMU *imu);

#endif
