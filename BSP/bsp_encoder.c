
#include "stm32f10x.h"
#include "bsp_encoder.h"
#include "bsp_timer.h"

#define MAX_SAMPLE_GAP_MS 20u

static uint32_t last_sample_ms;
static uint32_t quiet_since[2];
static uint32_t motion_events[2];
static bool sampled;

/* 上一次读取的定时器计数 */
static uint16_t left_last = 0;
static uint16_t right_last = 0;

/* 最近一次更新的脉冲增量 */
static int16_t left_delta = 0;
static int16_t right_delta = 0;

/* 累计脉冲数 */
static int32_t left_total = 0;
static int32_t right_total = 0;

static int32_t Encoder_Accumulate(int32_t total, int16_t delta)
{
    if (delta > 0 && total > INT32_MAX - delta)
        return INT32_MAX;
    if (delta < 0 && total < INT32_MIN - delta)
        return INT32_MIN;
    return total + delta;
}


/* 计算16位计数器的差值，处理溢出 */
static int16_t Encoder_CalcDelta(
    uint16_t current,
    uint16_t *last)
{
    int32_t delta;

    delta = (int32_t)current - (int32_t)(*last);

    if (delta > 32767)
        delta -= 65536;
    else if (delta < -32768)
        delta += 65536;

    *last = current;

    return (int16_t)delta;
}


/* 初始化编码器 */
void Encoder_Init(void)
{
    /* 开启 GPIOA、GPIOB 时钟 */
    RCC->APB2ENR |=
        (1UL << 2) | (1UL << 3);

    /* 开启 TIM3、TIM4 时钟 */
    RCC->APB1ENR |=
        (1UL << 1) | (1UL << 2);

    /* PA6、PA7 配置为上拉输入 */
    GPIOA->CRL &= ~(0xFFUL << 24);
    GPIOA->CRL |=  (0x88UL << 24);

    GPIOA->BSRR = (1UL << 6) | (1UL << 7);

    /* PB6、PB7 配置为上拉输入 */
    GPIOB->CRL &= ~(0xFFUL << 24);
    GPIOB->CRL |=  (0x88UL << 24);

    GPIOB->BSRR = (1UL << 6) | (1UL << 7);


    /* ================= 左轮 TIM3 ================= */

    TIM3->CR1 = 0;
    TIM3->PSC = 0;
    TIM3->ARR = 0xFFFF;

    /* CH1、CH2 配置为输入 */
    /* 输入滤波，减少干扰 */
    TIM3->CCMR1 = 0x3131;

    /* 开启 CH1、CH2 */
    TIM3->CCER = 0x0011;

    /* 编码器模式3 */
    TIM3->SMCR = 0x0003;

    TIM3->CNT = 0;

    TIM3->EGR = 1;

    TIM3->CR1 = 1;


    /* ================= 右轮 TIM4 ================= */

    TIM4->CR1 = 0;
    TIM4->PSC = 0;
    TIM4->ARR = 0xFFFF;

    TIM4->CCMR1 = 0x3131;

    TIM4->CCER = 0x0011;

    TIM4->SMCR = 0x0003;

    TIM4->CNT = 0;

    TIM4->EGR = 1;

    TIM4->CR1 = 1;


    /* 软件变量清零 */
    Encoder_Reset();
}


/* 更新编码器数据 */
void Encoder_Update(void)
{
    uint32_t now = Timer_Now();
    bool gap = !sampled || now - last_sample_ms > MAX_SAMPLE_GAP_MS;
    left_delta = Encoder_CalcDelta(
        (uint16_t)TIM3->CNT,
        &left_last
    );

    right_delta = Encoder_CalcDelta(
        (uint16_t)TIM4->CNT,
        &right_last
    );

    left_total = Encoder_Accumulate(left_total, left_delta);
    right_total = Encoder_Accumulate(right_total, right_delta);
    if (left_delta != 0)
        ++motion_events[ENCODER_LEFT];
    if (right_delta != 0)
        ++motion_events[ENCODER_RIGHT];
    if (gap || left_delta != 0)
        quiet_since[ENCODER_LEFT] = now;
    if (gap || right_delta != 0)
        quiet_since[ENCODER_RIGHT] = now;
    last_sample_ms = now;
    sampled = true;
}

uint32_t Encoder_MotionEvents(Encoder_Wheel wheel)
{
    return motion_events[wheel];
}

bool Encoder_QuietFor(Encoder_Wheel wheel, uint32_t duration_ms)
{
    TIM_TypeDef *timer = wheel == ENCODER_LEFT ? TIM3 : TIM4;
    uint16_t last = wheel == ENCODER_LEFT ? left_last : right_last;
    return sampled && Timer_Now() - last_sample_ms <= MAX_SAMPLE_GAP_MS &&
           last_sample_ms - quiet_since[wheel] >= duration_ms &&
           (timer->CR1 & TIM_CR1_CEN) != 0u && timer->CNT == last;
}


/* 获取左轮脉冲增量 */
int16_t Encoder_GetLeftDelta(void)
{
    return left_delta;
}


/* 获取右轮脉冲增量 */
int16_t Encoder_GetRightDelta(void)
{
    return right_delta;
}


/* 获取左轮累计脉冲 */
int32_t Encoder_GetLeftTotal(void)
{
    return left_total;
}


/* 获取右轮累计脉冲 */
int32_t Encoder_GetRightTotal(void)
{
    return right_total;
}


/* 清零编码器 */
void Encoder_Reset(void)
{
    sampled = false;
    TIM3->CNT = 0;
    TIM4->CNT = 0;

    left_last = 0;
    right_last = 0;

    left_delta = 0;
    right_delta = 0;

    left_total = 0;
    right_total = 0;
}
