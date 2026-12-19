#ifndef APP_TUNE_H
#define APP_TUNE_H

#include <stdbool.h>
#include <stdint.h>

bool Tune_Start(uint32_t now);
bool Tune_Keep(uint32_t now);
bool Tune_Active(void);
void Tune_Cancel(void);
void Tune_Step(uint32_t now);
unsigned Tune_Status(void);
typedef struct {
    unsigned phase, pins;
    int pwm;
    int32_t left, right;
    uint32_t ms, travel, first_ms, last_ms;
} Tune_Diagnostic;
const Tune_Diagnostic *Tune_LastPulse(void);

#endif
