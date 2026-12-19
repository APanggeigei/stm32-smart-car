#ifndef CAR_CONFIG_H
#define CAR_CONFIG_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint32_t counts_per_wheel_rev;
    float circumference_m;
    int8_t encoder_sign, motor_sign;
    float kp, ki, kd;
} Car_WheelConfig;

typedef struct {
    bool motor_hardware_verified, encoders_calibrated, pid_calibrated;
    bool imu_enabled;
    uint32_t gps_baud, ground_baud;
    Car_WheelConfig left, right;
    uint16_t pwm_limit_permille;
    float max_wheel_speed_mps, track_width_m;
    int8_t gyro_yaw_sign;
    float arrival_radius_m, heading_gain;
    float feedforward[2]; /* PWM permille per m/s, from the stand session */
} Car_Config;

extern Car_Config car_config;

#endif
