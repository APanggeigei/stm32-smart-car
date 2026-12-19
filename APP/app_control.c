#include "app_control.h"
#include "car_config.h"
#include "bsp_encoder.h"
#include "bsp_motor.h"
#include <math.h>

typedef struct {
    float integral, last_measured;
    bool sampled;
} Pid_State;

static Pid_State left_pid, right_pid;
static Wheel_Speeds measured;

/* Trial watchdog policy, not an electrical current limit. Two net counts
 * reject single-edge jitter. Observe the interval BEFORE the next PID step. */
#define FEEDBACK_TIMEOUT_MS 100u
typedef struct {
    uint32_t elapsed;
    int32_t progress, direction;
} FeedbackWatch;

static FeedbackWatch watches[2];
static uint8_t feedback_fault;

static bool FeedbackLost(FeedbackWatch *watch, int32_t delta, uint32_t ms)
{
    if (!watch->direction)
        return false;
    watch->elapsed += ms;
    watch->progress += delta * watch->direction;
    if (watch->progress >= 2) {
        watch->progress = 0;
        watch->elapsed = 0;
    }
    return watch->elapsed >= FEEDBACK_TIMEOUT_MS;
}

static void TrackDrive(FeedbackWatch *watch, float target, bool powered)
{
    int32_t direction = target > 0 ? 1 : (target < 0 ? -1 : 0);
    if (direction != watch->direction)
        *watch = (FeedbackWatch){0};
    /* Start only when PWM is issued. Brief PID coasting with the same
     * target direction must not restart the no-progress timeout. */
    if (powered)
        watch->direction = direction;
}

uint8_t Control_FeedbackFault(void)
{
    return feedback_fault;
}

void Control_ClearFault(void)
{
    feedback_fault = 0;
}

static bool WheelCalibrated(const Car_WheelConfig *wheel)
{
    return wheel->counts_per_wheel_rev > 0 && isfinite(wheel->circumference_m) &&
           wheel->circumference_m > 0 &&
           (wheel->encoder_sign == 1 || wheel->encoder_sign == -1);
}

static bool PidCalibrated(const Car_WheelConfig *wheel)
{
    return isfinite(wheel->kp) && wheel->kp > 0 &&
           isfinite(wheel->ki) && wheel->ki >= 0 &&
           isfinite(wheel->kd) && wheel->kd >= 0;
}

uint8_t Control_Blockers(void)
{
    uint8_t mask = 0;
    if (!car_config.motor_hardware_verified ||
        (car_config.left.motor_sign != 1 && car_config.left.motor_sign != -1) ||
        (car_config.right.motor_sign != 1 && car_config.right.motor_sign != -1))
        mask |= 1u;
    if (!car_config.encoders_calibrated || !WheelCalibrated(&car_config.left) ||
        !WheelCalibrated(&car_config.right))
        mask |= 2u;
    if (!car_config.pid_calibrated || !PidCalibrated(&car_config.left) ||
        !PidCalibrated(&car_config.right))
        mask |= 4u;
    if (!car_config.pwm_limit_permille || car_config.pwm_limit_permille > MOTOR_SPEED_MAX ||
        !isfinite(car_config.max_wheel_speed_mps) || car_config.max_wheel_speed_mps <= 0)
        mask |= 8u;
    return mask;
}

bool Control_Ready(void)
{
    return Control_Blockers() == 0u;
}

bool Control_TargetAllowed(Wheel_Speeds target)
{
    float limit = car_config.max_wheel_speed_mps;
    return isfinite(limit) && limit > 0 &&
           fabsf(target.left_mps) <= limit && fabsf(target.right_mps) <= limit;
}

void Control_Stop(void)
{
    left_pid = (Pid_State){0};
    right_pid = (Pid_State){0};
    watches[0] = watches[1] = (FeedbackWatch){0};
    Motor_Stop();
}

static float Measure(const Car_WheelConfig *wheel, int16_t delta, float dt)
{
    /* Nominal values support telemetry. Control_Ready still requires calibration. */
    if (!WheelCalibrated(wheel))
        return 0;
    return delta * wheel->encoder_sign * wheel->circumference_m /
           ((float)wheel->counts_per_wheel_rev * dt);
}

static int16_t Pid(Pid_State *state, const Car_Config *config, unsigned side,
                   float target, float speed, float dt)
{
    const Car_WheelConfig *wheel = side ? &config->right : &config->left;
    float limit = config->pwm_limit_permille;
    float low = target < 0 ? -limit : 0;
    float high = target > 0 ? limit : 0;
    float error = target - speed;
    float derivative = state->sampled ? (state->last_measured - speed) / dt : 0;
    float increment = error * dt * wheel->ki;
    float base = config->feedforward[side] * target + wheel->kp * error + wheel->kd * derivative;
    float proposed = base + state->integral + increment;
    float output;

    if (target == 0) {
        *state = (Pid_State){0};
        return 0;
    }
    if ((proposed >= low || increment > 0) && (proposed <= high || increment < 0))
        state->integral = fminf(high, fmaxf(low, state->integral + increment));
    /* Do not use reverse torque to slow a wheel that is already too fast. */
    output = fminf(high, fmaxf(low, base + state->integral));
    state->last_measured = speed;
    state->sampled = true;
    return (int16_t)(output * wheel->motor_sign);
}

int16_t Control_TrialPwm(const Car_Config *candidate, unsigned side, float speed, uint32_t ms)
{
    return Pid(side ? &right_pid : &left_pid, candidate, side, speed,
               side ? measured.right_mps : measured.left_mps, (float)ms * 0.001f);
}

bool Control_Update(Wheel_Speeds target, uint32_t elapsed_ms, bool armed)
{
    float dt = (float)elapsed_ms * 0.001f;
    Encoder_Update();
    if (elapsed_ms == 0 || elapsed_ms > 20u) {
        measured = (Wheel_Speeds){0};
        Control_Stop();
        return false;
    }

    measured.left_mps = Measure(&car_config.left, Encoder_GetLeftDelta(), dt);
    measured.right_mps = Measure(&car_config.right, Encoder_GetRightDelta(), dt);
    if (!armed)
        return true;
    if (!Control_Ready() || !Control_TargetAllowed(target) ||
        !isfinite(measured.left_mps) || !isfinite(measured.right_mps) ||
        fabsf(measured.left_mps) > 2.0f * car_config.max_wheel_speed_mps ||
        fabsf(measured.right_mps) > 2.0f * car_config.max_wheel_speed_mps) {
        Control_Stop();
        return false;
    }

    if (FeedbackLost(&watches[0], Encoder_GetLeftDelta() * car_config.left.encoder_sign, elapsed_ms))
        feedback_fault |= 1u;
    if (FeedbackLost(&watches[1], Encoder_GetRightDelta() * car_config.right.encoder_sign, elapsed_ms))
        feedback_fault |= 2u;
    if (feedback_fault) {
        Control_Stop();
        return false;
    }

    /* Never let the other wheel keep driving through a direction interlock. */
    if (!Motor_SetLeft(Pid(&left_pid, &car_config, 0, target.left_mps, measured.left_mps, dt)) ||
        !Motor_SetRight(Pid(&right_pid, &car_config, 1, target.right_mps, measured.right_mps, dt))) {
        Control_Stop();
        return false;
    }
    uint8_t driven = Motor_DriveMask();
    TrackDrive(&watches[0], target.left_mps, (driven & 1u) != 0u);
    TrackDrive(&watches[1], target.right_mps, (driven & 2u) != 0u);
    return true;
}

Wheel_Speeds Control_Measured(void)
{
    return measured;
}
