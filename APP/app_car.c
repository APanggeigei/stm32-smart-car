#include "app_car.h"
#include "app_communication.h"
#include "app_navigation.h"
#include "app_tune.h"
#include "car_config.h"
#include "bsp_encoder.h"
#include "bsp_motor.h"
#include "bsp_timer.h"
#include "stm32f10x.h"
#include <math.h>
#include <stddef.h>

#define CONTROL_MS 10u
#define IMU_MS 10u
/* Three-wheel resting pose, refined using two 100-sample stationary runs. */
#define REST_ROLL_DEG (-178.81675f)
#define REST_PITCH_DEG 2.1924f
#define TELEMETRY_MS 200u
#define LINK_TIMEOUT_MS 1000u

/* Nominal 333 RPM gearbox, quadrature decoding and 65 mm tires. */
#define COUNTS_PER_REV (11u * 30u * 4u)
#define WHEEL_CIRCUMFERENCE_M (0.065f * 3.14159265f)

Car_Config car_config = {
    .left = {
        .counts_per_wheel_rev = COUNTS_PER_REV,
        .circumference_m = WHEEL_CIRCUMFERENCE_M,
        .encoder_sign = -1
    },
    .right = {
        .counts_per_wheel_rev = COUNTS_PER_REV,
        .circumference_m = WHEEL_CIRCUMFERENCE_M,
        .encoder_sign = 1
    },
    .gps_baud = 9600u,       /* u-blox NEO-7 factory UART profile */
    .ground_baud = 115200u,  /* project bench UART profile */
    .imu_enabled = true,
    .motor_hardware_verified = false,
    .encoders_calibrated = false,
    .pid_calibrated = false,
    .gyro_yaw_sign = 1, /* Clockwise positive on the inverted board. */
    .arrival_radius_m = 3.0f /* Outdoor GPS tolerance policy, not fix accuracy. */
};

static Wheel_Speeds target;
static Mpu_Sample imu;
static Car_Mode mode;
static uint32_t last_control, last_imu, last_telemetry, last_command;
static bool armed, imu_valid, imu_initialized, link_ready;
static bool wheel_motion;
static bool local_target, holding;
static float straight_yaw, straight_speed;

void Car_Init(void)
{
    SystemCoreClockUpdate();
    Motor_Init();
    if (!Timer_Init()) {
        for (;;)
            __WFI();
    }
    Encoder_Init();
    Gps_Init(car_config.gps_baud);
    link_ready = Communication_Init(car_config.ground_baud);
}

void Car_Stop(void)
{
    Tune_Cancel();
    local_target = holding = false;
    target = (Wheel_Speeds){0};
    mode = CAR_IDLE;
    armed = false;
    Control_Stop();
}

static bool Still(void)
{
    return Encoder_QuietFor(ENCODER_LEFT, MOTOR_BRAKE_MS) &&
           Encoder_QuietFor(ENCODER_RIGHT, MOTOR_BRAKE_MS);
}

bool Car_StartTune(uint32_t now)
{
    float yaw;
    if (armed || !link_ready || !imu_valid || !Nav_GetRelativeYaw(&yaw, now) ||
        !Tune_Start(now))
        return false;
    mode = CAR_TUNING;
    return true;
}

bool Car_Origin(uint32_t now)
{
    return !armed && !Tune_Active() && Still() && Nav_Origin(now);
}

bool Car_Arm(uint32_t now)
{
    float yaw;
    if (armed || Tune_Active() || !link_ready || !Control_Ready() ||
        (car_config.imu_enabled && (!Still() || !Nav_GetRelativeYaw(&yaw, now))))
        return false;
    Control_ClearFault();
    mode = CAR_IDLE;
    armed = true;
    last_command = now;
    return true;
}

bool Car_KeepAlive(uint32_t now)
{
    if (!armed)
        return mode == CAR_ARRIVED; /* A heartbeat may be in flight as we stop. */
    if (now - last_command >= LINK_TIMEOUT_MS) {
        Car_Stop();
        return false;
    }
    last_command = now;
    return true;
}

bool Car_SetManual(float left, float right, uint32_t now)
{
    Wheel_Speeds requested = {left, right};
    if (!armed || mode == CAR_NAVIGATING || !Control_TargetAllowed(requested) || !Car_KeepAlive(now))
        return false;
    bool equal = car_config.imu_enabled && fabsf(left - right) < 0.00001f && fabsf(left) > 0;
    if (equal && (!holding || left * straight_speed < 0) &&
        !Nav_GetRelativeYaw(&straight_yaw, now))
        return false;
    holding = equal;
    straight_speed = left;
    target = requested;
    mode = CAR_MANUAL;
    if (left == 0 && right == 0)
        Control_Stop();
    return true;
}

bool Car_LocalTarget(uint32_t epoch, float x, float y, float speed, uint32_t now, bool line)
{
    if (!armed || mode != CAR_IDLE || !Still() || !Car_KeepAlive(now) ||
        !Nav_SetLocal(epoch, x, y, speed, now, line))
        return false;
    local_target = true;
    mode = CAR_NAVIGATING;
    return true;
}

bool Car_SetHeading(float degrees, uint32_t now)
{
    return !armed && Nav_SetHeading(degrees, now);
}

bool Car_SetTarget(double latitude, double longitude, float speed, uint32_t now)
{
    /* A local approach, including its unpowered settling period, owns the wheels. */
    if (!armed || mode == CAR_MANUAL || local_target ||
        !Nav_SetTarget(latitude, longitude, speed, Gps_GetFix(now), now) ||
        !Car_KeepAlive(now))
        return false;
    local_target = false;
    mode = CAR_NAVIGATING;
    return true;
}

Car_Status Car_GetStatus(uint32_t now)
{
    Car_Status status = {
        .fix = Gps_GetFix(now), .imu = imu, .speed = Control_Measured(),
        .left_count = Encoder_GetLeftTotal(), .right_count = Encoder_GetRightTotal(),
        .mode = mode, .armed = armed, .ready = Control_Ready(), .imu_valid = imu_valid
    };
    if (status.imu_valid) {
        status.imu.roll_deg = remainderf(status.imu.roll_deg - REST_ROLL_DEG, 360.0f);
        status.imu.pitch_deg -= REST_PITCH_DEG;
    }
    status.heading_valid = Nav_GetHeading(&status.heading_deg, now);
    return status;
}

static void UpdateImu(uint32_t now)
{
    if (!car_config.imu_enabled || now - last_imu < IMU_MS)
        return;
    last_imu = now;
    if (!imu_initialized) {
        imu_initialized = Mpu6050_Init();
        return;
    }
    imu_valid = Mpu6050_Read(&imu);
    Nav_UpdateHeading(imu_valid ? &imu : NULL, armed || wheel_motion || Tune_Active(), Timer_Now());
    wheel_motion = false;
    if (!imu_valid)
        imu_initialized = false;
}

void Car_Task(void)
{
    uint32_t now = Timer_Now();
    uint32_t elapsed = now - last_control;

    if ((armed && now - last_command >= LINK_TIMEOUT_MS) ||
        ((armed || Tune_Active()) && elapsed > 20u))
        Car_Stop();

    Gps_Poll(now);
    Communication_Poll(now);
    UpdateImu(now);

    now = Timer_Now();
    elapsed = now - last_control;
    if (elapsed >= CONTROL_MS) {
        last_control = now;
        /* One common sample for navigation, feedback protection and the PID. */
        Encoder_Update();
        if (!Tune_Active())
            Nav_Integrate(now, elapsed);
        float yaw;
        if ((armed || Tune_Active()) && car_config.imu_enabled &&
            !Nav_GetRelativeYaw(&yaw, now))
            Car_Stop();
        if (mode == CAR_MANUAL && holding &&
            !Nav_Straight(straight_yaw, straight_speed, now, &target))
            Car_Stop();
        if (mode == CAR_NAVIGATING) {
            Nav_Result result = local_target ? Nav_LocalUpdate(now, &target) :
                                                Nav_Update(Gps_GetFix(now), now, &target);
            if (result != NAV_DRIVING) {
                Car_Stop();
                if (result == NAV_ARRIVED)
                    mode = CAR_ARRIVED;
            }
        }
        if (!Control_Update(target, elapsed, armed))
            Car_Stop();
        if (Tune_Active()) {
            Tune_Step(now);
            if (!Tune_Active()) {
                mode = CAR_IDLE;
                (void)Nav_Origin(now);
            }
        }
        wheel_motion |= Encoder_GetLeftDelta() != 0 || Encoder_GetRightDelta() != 0;
    }

    if (now - last_telemetry >= TELEMETRY_MS) {
        last_telemetry = now;
        Communication_Telemetry(now);
    }
}
