
#ifndef BSP_MOTOR_H
#define BSP_MOTOR_H

#include <stdbool.h>
#include <stdint.h>

/* 电机速度范围：-1000 ~ 1000 */
#define MOTOR_SPEED_MAX 1000
#define MOTOR_PWM_FREQ 2500UL
#define MOTOR_BRAKE_MS 120u

/* 初始化双电机驱动 */
void Motor_Init(void);

/* false 表示换向保护中。L298N 的 EN 为低时可能滑行。
 * TIM2 full remap: ENA=PA15, ENB=PB3. */
bool Motor_SetLeft(int16_t speed);

/* 设置右电机速度 */
bool Motor_SetRight(int16_t speed);

/* 同时设置左右电机速度 */
void Motor_SetSpeed(int16_t left, int16_t right);

/* 停止两个电机 */
void Motor_Stop(void);

/* PWM output requested by the EN driver, not measured bridge current. */
uint8_t Motor_DriveMask(void);
unsigned Motor_SamplePins(void);

#endif
