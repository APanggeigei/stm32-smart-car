
#include "stm32f10x.h"
#include "bsp_motor.h"
#include "bsp_encoder.h"
#include "bsp_timer.h"

/* 400 us period. Retain the original 5 percent threshold. */
#define MIN_PULSE_US 20UL
#define MIN_PWM ((MOTOR_PWM_FREQ * MIN_PULSE_US * MOTOR_SPEED_MAX + 999999UL) / 1000000UL)
#define LEFT_PWM_SHIFT  4u
#define RIGHT_PWM_SHIFT 12u

typedef struct {
    uint32_t brake_at;
    uint32_t events_at_start;
    int8_t last_direction;
    bool driving;
    bool saw_motion;
} Motor_State;

static Motor_State motors[2];

/* 左电机方向引脚 */
#define LEFT_IN1  12
#define LEFT_IN2  13

/* 右电机方向引脚 */
#define RIGHT_IN1 14
#define RIGHT_IN2 15

/* TIM2 full remap routes CH1/CH2 to PA15/PB3. */
static uint32_t Motor_GetTimerClock(void)
{
    uint32_t ppre1;
    uint32_t divider;

    ppre1 = (RCC->CFGR >> 8) & 0x07;

    if (ppre1 < 4)
        divider = 1;
    else
        divider = 1UL << (ppre1 - 3);

    return (SystemCoreClock / divider) *
           ((divider == 1) ? 1 : 2);
}

/* 计算 PWM 占空比 */
static uint16_t Motor_GetDuty(int16_t speed)
{
    uint32_t magnitude;
    uint32_t period;

    if (speed >= 0)
        magnitude = (uint32_t)speed;
    else
        magnitude = (uint32_t)(-(int32_t)speed);

    if (magnitude < MIN_PWM)
        return 0;
    if (magnitude > MOTOR_SPEED_MAX - MIN_PWM)
        magnitude = MOTOR_SPEED_MAX - MIN_PWM;

    period = (uint32_t)TIM2->ARR + 1u;

    return (uint16_t)(
        magnitude * period / MOTOR_SPEED_MAX
    );
}

/* 设置电机方向 */
static void Motor_SetDirection(
    uint8_t pin1,
    uint8_t pin2,
    int16_t speed)
{
    if (speed > 0)
    {
        GPIOB->BSRR = (1UL << pin1) | (1UL << (pin2 + 16u));
    }
    else if (speed < 0)
    {
        GPIOB->BSRR = (1UL << pin2) | (1UL << (pin1 + 16u));
    }
    else
    {
        GPIOB->BRR =
            (1UL << pin1) | (1UL << pin2);
    }
}

/* Force the output low and clear its active/shadow compare independently. */
static void Motor_DisableChannel(volatile uint16_t *compare, uint32_t shift)
{
    uint32_t preload = 1u << (shift - 1u);

    /* Keep PWM1 selected. Clear active compare, then its preload. */
    TIM2->CCMR1 &= (uint16_t)~preload;
    *compare = 0;
    TIM2->CCMR1 |= preload;
    *compare = 0;
}

/* L298N and IBT-2: low EN disables drive. Retain direction across STOP. */
static bool Motor_SetChannel(volatile uint16_t *compare, uint32_t shift,
                            uint8_t pin1, uint8_t pin2, Encoder_Wheel wheel,
                            int16_t command)
{
    Motor_State *state = &motors[wheel];
    uint16_t duty = Motor_GetDuty(command);
    int8_t requested = command > 0 ? 1 : -1;
    bool reversing = state->last_direction != 0 && requested != state->last_direction;

    if (duty == 0u || (reversing && state->driving)) {
        Motor_DisableChannel(compare, shift);
        Motor_SetDirection(pin1, pin2, 0);
        if (state->driving) {
            state->brake_at = Timer_Now();
            state->saw_motion = Encoder_MotionEvents(wheel) != state->events_at_start;
            state->driving = false;
        }
        return duty == 0u;
    }

    if (reversing && (!state->saw_motion ||
                      Timer_Now() - state->brake_at < MOTOR_BRAKE_MS ||
                      !Encoder_QuietFor(wheel, MOTOR_BRAKE_MS)))
        return false;

    if (!state->driving) {
        state->events_at_start = Encoder_MotionEvents(wheel);
        Motor_SetDirection(pin1, pin2, command);
        state->last_direction = requested;
        state->driving = true;
    }
    *compare = duty;
    return true;
}

/* 初始化电机驱动 */
void Motor_Init(void)
{
    uint32_t period;

    /* 开启 AFIO、GPIOA、GPIOB 时钟 */
    RCC->APB2ENR |=
        (1UL << 0) | (1UL << 2) | (1UL << 3);

    /* Keep SWD, disable JTAG, and fully remap TIM2.
     * ENA=PA15, ENB=PB3. PB0/PB1 share TIM3 used by the encoder. */
    AFIO->MAPR = (AFIO->MAPR & ~(7UL << 24) & ~(3UL << 8)) |
                 (2UL << 24) | (3UL << 8);

    /* 开启 TIM2 时钟 */
    RCC->APB1ENR |= (1UL << 0);

    /* TIM2 full remap: PA15=CH1 to ENA, PB3=CH2 to ENB. */
    GPIOB->BRR = (1UL << 3);
    GPIOB->CRL = (GPIOB->CRL & ~(0xFUL << 12)) | (0xBUL << 12);
    GPIOA->BRR = (1UL << 15);
    GPIOA->CRH = (GPIOA->CRH & ~(0xFUL << 28)) | (0xBUL << 28);

    /* PB12..15: L298N IN1..4 or static RPWM/LPWM on the IBT-2 pair. */
    GPIOB->BRR = 0xF000UL;

    GPIOB->CRH &= ~0xFFFF0000UL;
    GPIOB->CRH |=  0x33330000UL;

    /* 计算 5 kHz PWM 周期 */
    period = Motor_GetTimerClock() /
             MOTOR_PWM_FREQ;

    if (period < 2)
        period = 2;

    if (period > 65536UL)
        period = 65536UL;

    /* 配置 TIM2 */
    TIM2->CR1 = 0;
    TIM2->PSC = 0;
    TIM2->ARR = (uint16_t)(period - 1);

    /* CH1、CH2 设置为 PWM 模式1 */
    TIM2->CCMR1 =
        (6UL << 4)  |
        (1UL << 3)  |
        (6UL << 12) |
        (1UL << 11);

    /* 开启 CH1、CH2 输出 */
    TIM2->CCER =
        (1UL << 0) |
        (1UL << 4);

    /* 初始占空比为0 */
    TIM2->CCR1 = 0;
    TIM2->CCR2 = 0;

    /* 更新寄存器 */
    TIM2->EGR = 1;

    /* 开启自动重装载预装载及定时器 */
    TIM2->CR1 =
        (1UL << 7) |
        (1UL << 0);

    Motor_Stop();
}

/* 设置左电机 */
bool Motor_SetLeft(int16_t speed)
{
    /* Crossed output wires: bridge B feeds the physical left wheel. */
    return Motor_SetChannel(&TIM2->CCR2, RIGHT_PWM_SHIFT, RIGHT_IN1, RIGHT_IN2,
                            ENCODER_LEFT, speed);
}

/* 设置右电机 */
bool Motor_SetRight(int16_t speed)
{
    return Motor_SetChannel(&TIM2->CCR1, LEFT_PWM_SHIFT, LEFT_IN1, LEFT_IN2,
                            ENCODER_RIGHT, speed);
}

/* 同时设置左右电机 */
void Motor_SetSpeed(int16_t left, int16_t right)
{
    Motor_SetLeft(left);
    Motor_SetRight(right);
}

/* 停止电机 */
void Motor_Stop(void)
{
    Motor_SetLeft(0);
    Motor_SetRight(0);
}

/* One bounded sample window per stand pulse. Bits 0/1 and 2/3
 * mean low/high observed on ENA and ENB. Bits 4..7 are IN1..4. */
unsigned Motor_SamplePins(void)
{
    unsigned seen = (GPIOB->IDR >> 8) & 0xf0u;
    uint32_t budget = SystemCoreClock / 2000u;
    uint32_t start = DWT->CYCCNT;
    for (unsigned i = 0; i < 4096u; ++i) {
        seen |= (GPIOA->IDR & (1u << 15)) ? 2u : 1u;
        seen |= (GPIOB->IDR & (1u << 3)) ? 8u : 4u;
        if (DWT->CYCCNT - start >= budget) break;
    }
    return seen;
}

uint8_t Motor_DriveMask(void)
{
    return (uint8_t)((motors[ENCODER_LEFT].driving ? 1u : 0u) |
                     (motors[ENCODER_RIGHT].driving ? 2u : 0u));
}

