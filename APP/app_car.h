#ifndef APP_CAR_H
#define APP_CAR_H

#include "app_control.h"
#include "bsp_gps.h"
#include "bsp_mpu6050.h"

typedef enum { CAR_IDLE, CAR_MANUAL, CAR_NAVIGATING, CAR_ARRIVED, CAR_TUNING } Car_Mode;

typedef struct {
    Gps_Fix fix;
    Mpu_Sample imu;
    Wheel_Speeds speed;
    int32_t left_count, right_count;
    float heading_deg;
    Car_Mode mode;
    bool armed, ready, imu_valid, heading_valid;
} Car_Status;

void Car_Init(void);
void Car_Task(void);
void Car_Stop(void);
bool Car_Arm(uint32_t now);
bool Car_StartTune(uint32_t now);
bool Car_Origin(uint32_t now);
bool Car_LocalTarget(uint32_t epoch, float x, float y, float speed, uint32_t now, bool line);
bool Car_KeepAlive(uint32_t now);
bool Car_SetManual(float left, float right, uint32_t now);
bool Car_SetHeading(float degrees, uint32_t now);
bool Car_SetTarget(double latitude, double longitude, float speed, uint32_t now);
Car_Status Car_GetStatus(uint32_t now);

#endif
