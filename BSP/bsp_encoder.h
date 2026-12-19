#ifndef BSP_ENCODER_H
#define BSP_ENCODER_H

#include <stdbool.h>
#include <stdint.h>

typedef enum { ENCODER_LEFT, ENCODER_RIGHT } Encoder_Wheel;

void Encoder_Init(void);
void Encoder_Update(void);
void Encoder_Reset(void);
int16_t Encoder_GetLeftDelta(void);
int16_t Encoder_GetRightDelta(void);
int32_t Encoder_GetLeftTotal(void);
int32_t Encoder_GetRightTotal(void);

/* Updated by Encoder_Update. A sampling gap invalidates the quiet interval. */
uint32_t Encoder_MotionEvents(Encoder_Wheel wheel);
bool Encoder_QuietFor(Encoder_Wheel wheel, uint32_t duration_ms);

#endif
