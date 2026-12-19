#ifndef YAW_FILTER_H
#define YAW_FILTER_H

#include "bsp_mpu6050.h"
#include <math.h>
#include <stddef.h>

static bool Stable(const Mpu_Sample *s, const Mpu_Sample *ref)
{
    /* Gross motion / mount checks. Slow constant rotation still biases calibration. */
    return s->az_g < -0.8f && s->az_g > -1.25f &&
           fabsf(s->ax_g) < 0.35f && fabsf(s->ay_g) < 0.35f &&
           fabsf(s->ax_g-ref->ax_g) < 0.05f && fabsf(s->ay_g-ref->ay_g) < 0.05f &&
           fabsf(s->az_g-ref->az_g) < 0.05f &&
           fabsf(s->gx_dps) < 5.0f && fabsf(s->gy_dps) < 5.0f &&
           fabsf(s->gz_dps) < 3.0f && fabsf(s->gz_dps-ref->gz_dps) < 0.8f;
}

typedef struct {
    float yaw, bias, previous, area;
    uint32_t window_ms, quiet_ms;
    Mpu_Sample anchor;
    const char *last_event;
} YawFilter;

/* Calibration still requires a level bench. A fixed tilt after a turn
 * does not by itself mean the chassis is moving. */
static const char *Motion(const Mpu_Sample *s, const Mpu_Sample *ref,
                          float rate, bool wheel)
{
    if (wheel) return "WHEEL";
    if (fabsf(rate) > 0.65f) return "TURN";
    if (fabsf(s->gx_dps) >= 5.0f || fabsf(s->gy_dps) >= 5.0f)
        return "ROCK";
    float g2 = s->ax_g*s->ax_g + s->ay_g*s->ay_g + s->az_g*s->az_g;
    if (s->az_g >= -0.7f || g2 < 0.64f || g2 > 1.5625f)
        return "POSE";
    if (fabsf(s->ax_g-ref->ax_g) >= 0.05f ||
        fabsf(s->ay_g-ref->ay_g) >= 0.05f ||
        fabsf(s->az_g-ref->az_g) >= 0.05f)
        return "ACC";
    return NULL;
}

/* Trial thresholds for the level bench. Keep tentative angle until the
 * window closes so the start of an actual turn is never clipped. */
__attribute__((noinline)) static void YawStep(YawFilter *f, const Mpu_Sample *s,
                                              uint32_t ms, bool wheel)
{
    float rate = s->gz_dps - f->bias;
    float delta = (f->previous + rate) * 0.0005f * (float)ms;
    f->previous = rate;
    if (!f->window_ms)
        f->anchor = *s;
    f->area += delta;
    f->window_ms += ms;
    const char *reason = Motion(s, &f->anchor, rate, wheel);
    if (!reason && f->window_ms < 250u)
        return;
    float mean = f->area * 1000.0f / (float)f->window_ms;
    if (reason || fabsf(mean) > 0.08f) {
        f->last_event = reason ? reason : "MEAN";
        f->yaw += f->area;
        f->quiet_ms = 0;
    } else {
        if (f->quiet_ms < 1000u)
            f->quiet_ms += f->window_ms;
        if (f->quiet_ms < 1000u) {
            f->yaw += f->area;
        } else {
            /* Slow bias tracking, only after sustained stillness. */
            float correction = mean * 0.025f;
            f->bias += correction;
            f->previous -= correction;
        }
    }
    f->area = 0;
    f->window_ms = 0;
}

#endif
