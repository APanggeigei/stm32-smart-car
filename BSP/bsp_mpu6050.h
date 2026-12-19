#ifndef BSP_MPU6050_H
#define BSP_MPU6050_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float ax_g, ay_g, az_g;
    float gx_dps, gy_dps, gz_dps;
    float roll_deg, pitch_deg;
} Mpu_Sample;

bool Mpu6050_Init(void);
uint8_t Mpu6050_Address(void);
bool Mpu6050_Read(Mpu_Sample *sample);

#endif
