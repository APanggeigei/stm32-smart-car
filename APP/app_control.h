#ifndef APP_CONTROL_H
#define APP_CONTROL_H

#include <stdbool.h>
#include <stdint.h>
#include "car_config.h"

typedef struct {
    float left_mps, right_mps;
} Wheel_Speeds;

bool Control_Ready(void);
bool Control_TargetAllowed(Wheel_Speeds target);
uint8_t Control_Blockers(void);
uint8_t Control_FeedbackFault(void);
void Control_ClearFault(void);
void Control_Stop(void);
bool Control_Update(Wheel_Speeds target, uint32_t elapsed_ms, bool armed);
Wheel_Speeds Control_Measured(void);
int16_t Control_TrialPwm(const Car_Config *candidate, unsigned side, float speed, uint32_t ms);

#endif
