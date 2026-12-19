/* Raised-wheel commissioning. Never starts on boot, ARM or KEEP. */
#include "app_tune.h"
#include "app_control.h"
#include "bsp_encoder.h"
#include "bsp_motor.h"
#include <math.h>

enum {
    IDLE, LEFT_POS, LEFT_NEG, RIGHT_POS, RIGHT_NEG, CHECK_LEFT, CHECK_RIGHT, DONE,
    CANCELLED = 10, LINK_LOST, NOT_QUIET, CROSS_WHEEL, NO_COUNT, BAD_DIRECTION,
    UNSTABLE, MISMATCH, TRACKING, INHIBITED
};
/* Constant open-loop duty per stand step. No retries. */
enum { STEP_PWM = 700, DRIVE_LIMIT = 950, STEP_MS = 300, LINK_MS = 400, COAST_MS = 120 };
static unsigned phase;
static bool running, pending, have_tick;
static uint32_t last_keep, since, previous, progress_ms;
static int32_t count, other, progress, mid, late;
static uint32_t mid_ms, late_ms;
static float positive, positive_tau, slowest, requested;
static int sign;
static Car_Config trial;
static Tune_Diagnostic pulse;
const Tune_Diagnostic *Tune_LastPulse(void) { return &pulse; }

static bool Quiet(void)
{
    return Encoder_QuietFor(ENCODER_LEFT, COAST_MS) &&
           Encoder_QuietFor(ENCODER_RIGHT, COAST_MS);
}

static void End(unsigned status)
{
    Control_Stop();
    running = pending = false;
    phase = status;
}

unsigned Tune_Status(void) { return running && phase == DONE ? CHECK_RIGHT : phase; }
bool Tune_Active(void) { return running; }
void Tune_Cancel(void) { if (running) End(CANCELLED); }

bool Tune_Start(uint32_t now)
{
    if (running || !Quiet() || Motor_DriveMask())
        return false;
    Control_Stop();
    car_config.motor_hardware_verified = false;
    car_config.encoders_calibrated = false;
    car_config.pid_calibrated = false;
    car_config.max_wheel_speed_mps = 0;
    car_config.pwm_limit_permille = 0;
    trial = car_config;
    trial.pwm_limit_permille = STEP_PWM;
    slowest = INFINITY;
    running = pending = true;
    have_tick = false;
    phase = LEFT_POS;
    pulse = (Tune_Diagnostic){0};
    since = previous = last_keep = now;
    return true;
}

bool Tune_Keep(uint32_t now)
{
    if (!running || now - last_keep >= LINK_MS)
        return false;
    last_keep = now;
    have_tick = true;
    return true;
}

static bool Apply(unsigned side, int16_t pwm)
{
    return side ? Motor_SetRight(pwm) : Motor_SetLeft(pwm);
}

static void FinishPulse(unsigned side, uint32_t ms)
{
    Car_WheelConfig *wheel = side ? &trial.right : &trial.left;
    float metres = wheel->circumference_m / (float)wheel->counts_per_wheel_rev;
    float speed = (float)(count - late) * metres * 1000.0f / (float)(ms - late_ms);
    float middle = (float)(late - mid) * metres * 1000.0f / (float)(late_ms - mid_ms);
    float magnitude = fabsf(speed);
    if (magnitude < 0.04f || magnitude > 1.30f ||
        fabsf(middle - speed) > 0.35f * magnitude) {
        End(UNSTABLE);
        return;
    }
    if (phase >= CHECK_LEFT) {
        if (fabsf(speed - requested) > 0.30f * requested) {
            End(TRACKING);
            return;
        }
    } else {
        /* Area between the final step speed and the recorded response
         * estimates the lag of a first-order wheel model. */
        float tau = fmaxf(0.01f, (float)ms * 0.001f - (float)count * metres / speed);
        slowest = fminf(slowest, magnitude);
        if (phase == LEFT_POS || phase == RIGHT_POS) {
            positive = speed;
            positive_tau = tau;
        } else {
            if (speed * positive >= 0 || fabsf(positive) > 1.5f * magnitude ||
                magnitude > 1.5f * fabsf(positive)) {
                End(BAD_DIRECTION);
                return;
            }
            float inverse = (2.0f * STEP_PWM) / (magnitude + fabsf(positive));
            float lag = (tau + positive_tau) * 0.5f;
            float response = fmaxf(0.12f, 3.0f * lag);
            wheel->motor_sign = positive > 0 ? 1 : -1;
            trial.feedforward[side] = inverse;
            wheel->kp = lag * inverse / response;
            wheel->ki = inverse / response;
            wheel->kd = 0;
        }
        if (phase == RIGHT_NEG) {
            float ratio = trial.feedforward[0] / trial.feedforward[1];
            if (ratio < 0.5f || ratio > 2.0f) {
                End(MISMATCH);
                return;
            }
            /* Check tracking at the original stand speed. */
            requested = floorf(7500.0f * slowest) / 10000.0f;
        }
    }
    pending = true;
    phase++;
}

void Tune_Step(uint32_t now)
{
    if (!running)
        return;
    uint32_t elapsed = now - previous;
    uint32_t ms = now - since;
    previous = now;
    unsigned side = phase == RIGHT_POS || phase == RIGHT_NEG || phase == CHECK_RIGHT;
    if (now - last_keep >= LINK_MS || elapsed > 20u) {
        End(LINK_LOST);
        return;
    }
    if (pending) {
        if (ms > 2000u) {
            End(NOT_QUIET);
            return;
        }
        if (!have_tick || ms < COAST_MS || !Quiet())
            return;
        if (phase == DONE) {
            trial.motor_hardware_verified = true;
            trial.encoders_calibrated = true;
            trial.pid_calibrated = true;
            /* Command ceilings only. Stand tuning does not prove top speed. */
            trial.max_wheel_speed_mps = 1.0f;
            trial.pwm_limit_permille = DRIVE_LIMIT;
            car_config = trial;
            Control_ClearFault();
            End(DONE);
            return;
        }
        pending = false;
        since = progress_ms = now;
        count = other = progress = sign = 0;
        mid_ms = late_ms = 0;
        int16_t pwm = (phase == LEFT_NEG || phase == RIGHT_NEG) ? -STEP_PWM : STEP_PWM;
        if (phase >= CHECK_LEFT)
            pwm = Control_TrialPwm(&trial, side, requested, 10u);
        pulse = (Tune_Diagnostic){.phase = phase, .pwm = pwm};
        if (!Apply(side, pwm) || !(Motor_DriveMask() & (1u << side)))
            End(INHIBITED);
        return;
    }
    if (!pulse.pins) pulse.pins = Motor_SamplePins();
    pulse.ms = ms;
    int32_t raw_left = Encoder_GetLeftDelta(), raw_right = Encoder_GetRightDelta();
    pulse.left += raw_left;
    pulse.right += raw_right;
    int32_t left = raw_left * trial.left.encoder_sign;
    int32_t right = raw_right * trial.right.encoder_sign;
    int32_t delta = side ? right : left;
    /* Distinguish zero net displacement from zero observed movement.
       This diagnostic never refreshes the progress watchdog. */
    if (delta) {
        if (!pulse.travel) pulse.first_ms = ms;
        pulse.last_ms = ms;
        pulse.travel += (uint32_t)(delta < 0 ? -delta : delta);
    }
    count += delta;
    other += side ? left : right;
    if (other > 2 || other < -2) {
        End(CROSS_WHEEL);
        return;
    }
    if (!sign && (count >= 2 || count <= -2))
        sign = count > 0 ? 1 : -1;
    if ((phase >= CHECK_LEFT && sign < 0) || delta * sign < -2) {
        End(BAD_DIRECTION);
        return;
    }
    if ((count - progress) * sign >= 2) {
        progress_ms = now;
        progress = count;
    }
    if (now - progress_ms >= 100u) {
        End(NO_COUNT);
        return;
    }
    if (!mid_ms && ms >= 100u) { mid = count; mid_ms = ms; }
    if (!late_ms && ms >= 200u) { late = count; late_ms = ms; }
    if (ms >= STEP_MS) {
        Control_Stop();
        since = now;
        FinishPulse(side, ms);
    } else if (phase >= CHECK_LEFT &&
               !Apply(side, Control_TrialPwm(&trial, side, requested, elapsed))) {
        End(INHIBITED);
    }
}
