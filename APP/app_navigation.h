#ifndef APP_NAVIGATION_H
#define APP_NAVIGATION_H

#include "app_control.h"
#include "bsp_gps.h"
#include "bsp_mpu6050.h"

typedef enum { NAV_INVALID, NAV_DRIVING, NAV_ARRIVED } Nav_Result;
typedef struct {
    float x, y, yaw;
    uint32_t epoch;
} LocalPose;

LocalPose Nav_Pose(void);
bool Nav_Origin(uint32_t now);
void Nav_Integrate(uint32_t now, uint32_t elapsed);
bool Nav_SetLocal(uint32_t epoch, float x, float y, float speed, uint32_t now, bool line);
Nav_Result Nav_LocalUpdate(uint32_t now, Wheel_Speeds *speeds);
bool Nav_Straight(float yaw, float speed, uint32_t now, Wheel_Speeds *speeds);

void Nav_UpdateHeading(const Mpu_Sample *sample, bool moving, uint32_t now);
bool Nav_GetRelativeYaw(float *degrees, uint32_t now);
bool Nav_SetHeading(float degrees, uint32_t now);
bool Nav_GetHeading(float *degrees, uint32_t now);
bool Nav_SetTarget(double lat, double lon, float speed_mps, Gps_Fix fix, uint32_t now);
Nav_Result Nav_Update(Gps_Fix fix, uint32_t now, Wheel_Speeds *speeds);

#endif
