#include "app_navigation.h"
#include "car_config.h"
#include "yaw_filter.h"
#include "bsp_encoder.h"
#include "bsp_motor.h"
#include <math.h>

#define PI 3.14159265358979323846
#define RAD (PI / 180.0)
#define HEADING_MAX_AGE_MS 60000u
#define IMU_MAX_GAP_MS 30u

static double target_lat, target_lon;
static float cruise_speed, heading;
static uint32_t last_imu_ms, heading_seed_ms;
static bool yaw_ready, have_heading;
static YawFilter filter;
static uint32_t calibration_ms, samples;
static bool recovery_pending;
static uint32_t rest_ms;
static float rest_area, first_area;
static uint32_t first_ms;
static Mpu_Sample rest_anchor;
static LocalPose local;
static uint32_t generation, route_start, last_progress, turn_end;
static float origin_yaw, local_x, local_y, best_distance;
static bool turning, settling;
static bool straight_line;
static float line_x, line_y, line_yaw;
/* Position estimates are in metres. Never resume power after the final cut. */
#define FINAL_TOLERANCE_M 0.010f
static bool coasting, approaching;
static uint32_t cut_ms;
static float approach_speed, cut_speed, cut_x, cut_y, cut_yaw;
/* Equivalent free-roll time, refined from clean stops on the same run. */
static float coast_s = 0.055f;

/* Re-estimate once after a stop. The shorter V3 windows still track small
 * changes continuously. A turn without wheel feedback can mimic bias. */
static void RecoverAfterStop(const Mpu_Sample *sample, uint32_t elapsed, bool moving)
{
    if (moving) {
        recovery_pending = true;
        rest_ms = 0;
        return;
    }
    if (!recovery_pending)
        return;
    if (!rest_ms) {
        rest_anchor = *sample;
        rest_area = 0;
    }
    float rate = sample->gz_dps - filter.bias;
    if (Motion(sample, &rest_anchor, rate, false) || !Stable(sample, &rest_anchor)) {
        rest_ms = 0;
        return;
    }
    rest_area += sample->gz_dps * (float)elapsed;
    if (rest_ms < 2500u && rest_ms + elapsed >= 2500u) {
        first_ms = rest_ms + elapsed;
        first_area = rest_area;
    }
    rest_ms += elapsed;
    if (rest_ms < 5000u)
        return;

    float bias = rest_area / (float)rest_ms;
    float change = first_area / (float)first_ms -
                   (rest_area - first_area) / (float)(rest_ms - first_ms);
    rest_ms = 0;
    if (fabsf(change) > 0.06f || fabsf(bias - filter.bias) > 0.32f)
        return;
    recovery_pending = false;
    filter.yaw += filter.area;
    filter.area = 0;
    filter.window_ms = 0;
    filter.quiet_ms = 1000u;
    filter.bias = bias;
    filter.previous = sample->gz_dps - bias;
}

static float WrapHeading(float degrees)
{
    float wrapped = fmodf(degrees, 360.0f);
    return wrapped < 0 ? wrapped + 360.0f : wrapped;
}

void Nav_UpdateHeading(const Mpu_Sample *sample, bool moving, uint32_t now)
{
    uint32_t elapsed = now - last_imu_ms;
    last_imu_ms = now;
    if (!sample || elapsed > IMU_MAX_GAP_MS || fabsf(sample->gz_dps) >= 249.0f) {
        yaw_ready = have_heading = false;
        local.epoch = 0;
        recovery_pending = false;
        rest_ms = 0;
        samples = 0;
        return;
    }
    if (yaw_ready) {
        YawStep(&filter, sample, elapsed, moving);
        RecoverAfterStop(sample, elapsed, moving);
        return;
    }
    if (!samples) {
        filter = (YawFilter){.anchor = *sample};
        calibration_ms = now;
    }
    if (moving || !Stable(sample, &filter.anchor)) {
        samples = 0;
        return;
    }
    filter.bias += sample->gz_dps;
    samples++;
    if (now - calibration_ms >= 5000u) {
        filter.bias /= (float)samples;
        filter.previous = sample->gz_dps - filter.bias;
        filter.quiet_ms = 1000u;
        yaw_ready = true;
    }
}

bool Nav_GetRelativeYaw(float *degrees, uint32_t now)
{
    if (!yaw_ready || now - last_imu_ms > IMU_MAX_GAP_MS)
        return false;
    *degrees = (filter.yaw + filter.area) * car_config.gyro_yaw_sign;
    return true;
}

LocalPose Nav_Pose(void) { return local; }

bool Nav_Origin(uint32_t now)
{
    if (!Nav_GetRelativeYaw(&origin_yaw, now))
        return false;
    if (++generation == 0u)
        generation = 1u;
    local = (LocalPose){ .epoch = generation };
    return true;
}

static float Travel(int16_t delta, const Car_WheelConfig *w)
{
    return (float)(delta * w->encoder_sign) * w->circumference_m / (float)w->counts_per_wheel_rev;
}

void Nav_Integrate(uint32_t now, uint32_t elapsed)
{
    float yaw;
    if (!Nav_GetRelativeYaw(&yaw, now)) {
        local = (LocalPose){0};
        return;
    }
    if (!local.epoch) {
        (void)Nav_Origin(now);
        return;
    }
    float ds = (Travel(Encoder_GetLeftDelta(), &car_config.left) +
                Travel(Encoder_GetRightDelta(), &car_config.right)) * 0.5f;
    /* Filter only the velocity used to predict run-on. Integrate all counts. */
    if (elapsed && elapsed <= 20u)
        approach_speed += (1000.0f * ds - approach_speed * (float)elapsed) /
                          (20.0f + (float)elapsed);
    else
        approach_speed = 0;
    float relative = yaw - origin_yaw;
    float mid = (local.yaw + relative) * 0.5f * (float)RAD;
    local.x += ds * sinf(mid);
    local.y += ds * cosf(mid);
    local.yaw = relative;
}

/* Clockwise yaw is positive. Limit the faster wheel to the requested speed. */
static Wheel_Speeds Steer(float forward, float error)
{
    float speed = fabsf(forward);
    float ratio = fmaxf(-0.65f, fminf(0.65f, error * 0.045f));
    float base = forward / (1.0f + fabsf(ratio));
    float offset = fabsf(base) * ratio;
    return (Wheel_Speeds){ fminf(speed, fmaxf(-speed, base + offset)),
                           fminf(speed, fmaxf(-speed, base - offset)) };
}

bool Nav_Straight(float yaw, float speed, uint32_t now, Wheel_Speeds *speeds)
{
    float current;
    if (!Nav_GetRelativeYaw(&current, now) || fabsf(yaw - current) > 35.0f)
        return false;
    *speeds = Steer(speed, yaw - current);
    return true;
}

bool Nav_SetLocal(uint32_t epoch, float x, float y, float speed, uint32_t now, bool line)
{
    float yaw;
    float distance = hypotf(x - local.x, y - local.y);
    if (!epoch || epoch != local.epoch || !Nav_GetRelativeYaw(&yaw, now) ||
        !(speed > 0 && speed <= car_config.max_wheel_speed_mps) ||
        !(distance > 0.05f && distance <= 10.0f))
        return false;
    straight_line = line;
    if (line) {
        /* Reject a stale straight-ahead selection if the chassis has moved. */
        line_yaw = yaw - origin_yaw;
        line_x = sinf(line_yaw * (float)RAD);
        line_y = cosf(line_yaw * (float)RAD);
        float end_x = local.x + 5.0f * line_x;
        float end_y = local.y + 5.0f * line_y;
        if (hypotf(end_x - x, end_y - y) > 0.05f)
            return false;
        x = end_x;
        y = end_y;
        distance = 5.0f;
    }
    local_x = x;
    local_y = y;
    cruise_speed = speed;
    route_start = last_progress = now;
    best_distance = distance;
    turning = settling = false;
    coasting = approaching = false;
    approach_speed = 0;
    return true;
}

/* For local goals only, taper the faster wheel from 80 to 50 mm/s over
 * the last 50..20 mm. Keep the original launch and pivot commands. */
static float ApproachLimit(float distance)
{
    float limit = distance >= 0.05f ? fmaxf(0.08f, distance)
                                   : fmaxf(0.05f, 0.03f + distance);
    return fminf(cruise_speed, limit);
}

static Nav_Result Seek(float error, float distance, uint32_t now, Wheel_Speeds *speeds, bool indoor)
{
    *speeds = (Wheel_Speeds){0};
    if (settling) {
        if (now - turn_end > 2000u)
            return NAV_INVALID;
        if (!Encoder_QuietFor(ENCODER_LEFT, MOTOR_BRAKE_MS) ||
            !Encoder_QuietFor(ENCODER_RIGHT, MOTOR_BRAKE_MS))
            return NAV_DRIVING;
        settling = false;
    }
    /* A short approach has too little space to recover a large initial angle. */
    float threshold = indoor && !approaching ? fminf(35.0f, 7.0f + 65.0f * distance) : 35.0f;
    if (fabsf(error) > threshold)
        turning = true;
    if (turning) {
        float release = 7.0f;
        if (indoor) {
            float rate = filter.previous * car_config.gyro_yaw_sign;
            release = fminf(8.0f, 1.5f + 0.045f * fmaxf(0, copysignf(1.0f, error) * rate));
        }
        if (fabsf(error) < release) {
            turning = false;
            settling = true;
            turn_end = now;
            return NAV_DRIVING;
        }
        float pivot = fminf(cruise_speed, 0.13f);
        if (error < 0) pivot = -pivot;
        *speeds = (Wheel_Speeds){pivot, -pivot};
    } else {
        if (indoor)
            approaching = true;
        float speed = indoor ? ApproachLimit(distance)
                             : fminf(cruise_speed, fmaxf(0.08f, distance));
        *speeds = Steer(speed, error);
    }
    return NAV_DRIVING;
}

static Nav_Result FinishLocal(uint32_t now, float remaining)
{
    /* Caller sends zero targets on every visit, including the first. */
    if (!coasting) {
        coasting = true;
        cut_ms = now;
        cut_speed = approach_speed;
        cut_x = local.x;
        cut_y = local.y;
        cut_yaw = local.yaw;
        return NAV_DRIVING;
    }
    if (now - cut_ms > 2000u)
        return NAV_INVALID;
    if (now - cut_ms < MOTOR_BRAKE_MS ||
        !Encoder_QuietFor(ENCODER_LEFT, MOTOR_BRAKE_MS) ||
        !Encoder_QuietFor(ENCODER_RIGHT, MOTOR_BRAKE_MS))
        return NAV_DRIVING;
    if (straight_line)
        return remaining <= 0.0f && remaining >= -0.02f ? NAV_ARRIVED : NAV_INVALID;
    if (remaining > FINAL_TOLERANCE_M)
        return NAV_INVALID;
    if (cut_speed > 0.035f && cut_speed < 0.14f && fabsf(local.yaw - cut_yaw) < 2.0f) {
        float a = cut_yaw * (float)RAD;
        float roll = (local.x - cut_x) * sinf(a) + (local.y - cut_y) * cosf(a);
        float estimate = roll / cut_speed;
        if (estimate >= 0.010f && estimate <= 0.110f)
            coast_s += 0.4f * (estimate - coast_s);
    }
    return NAV_ARRIVED;
}

Nav_Result Nav_LocalUpdate(uint32_t now, Wheel_Speeds *speeds)
{
    float yaw;
    *speeds = (Wheel_Speeds){0};
    if (!local.epoch || !Nav_GetRelativeYaw(&yaw, now) || now - route_start >= 120000u)
        return NAV_INVALID;
    float dx = local_x - local.x, dy = local_y - local.y;
    float remaining = straight_line ? dx*line_x + dy*line_y : hypotf(dx, dy);
    if (remaining + 0.01f < best_distance) {
        best_distance = remaining;
        last_progress = now;
    }
    if (now - last_progress > 10000u)
        return NAV_INVALID;
    if (straight_line) {
        /* Stop at the 5 m plane. Do not pivot toward a tiny residual at the end. */
        float lateral = dx*line_y - dy*line_x;
        if (fabsf(lateral) > 0.15f || fabsf(line_yaw - (yaw - origin_yaw)) > 20.0f)
            return NAV_INVALID;
        if (coasting || remaining <= 0.0f)
            return FinishLocal(now, remaining);
        float speed = ApproachLimit(remaining);
        float correction = atan2f(lateral, fminf(0.65f, 0.30f + 0.6f * speed)) / (float)RAD;
        *speeds = Steer(speed, line_yaw + correction - (yaw - origin_yaw));
        return NAV_DRIVING;
    }
    if (coasting)
        return FinishLocal(now, remaining);
    float error = remainderf(atan2f(dx,dy) / (float)RAD - local.yaw, 360.0f);
    if (approaching && remaining <= 0.03f) {
        /* Do not pivot or reverse around a nearly coincident target. */
        float ahead = remaining * cosf(error * (float)RAD);
        float lead = fminf(0.008f, fmaxf(0.001f, approach_speed * (coast_s + 0.005f)));
        if (ahead <= lead)
            return FinishLocal(now, remaining);
        error = fminf(12.0f, fmaxf(-12.0f, error * remaining / 0.03f));
    }
    return Seek(error, remaining, now, speeds, true);
}

bool Nav_SetHeading(float degrees, uint32_t now)
{
    float relative;
    if (!Nav_GetRelativeYaw(&relative, now) ||
        (car_config.gyro_yaw_sign != 1 && car_config.gyro_yaw_sign != -1) ||
        !(degrees >= 0 && degrees < 360.0f))
        return false;
    heading = degrees - relative;
    heading_seed_ms = now;
    have_heading = true;
    return true;
}

bool Nav_GetHeading(float *degrees, uint32_t now)
{
    float relative;
    if (!have_heading || !Nav_GetRelativeYaw(&relative, now) ||
        now - heading_seed_ms >= HEADING_MAX_AGE_MS)
        return false;
    *degrees = WrapHeading(heading + relative);
    return true;
}

bool Nav_SetTarget(double lat, double lon, float speed_mps, Gps_Fix fix, uint32_t now)
{
    float current;
    if (!fix.valid || !Nav_GetHeading(&current, now) ||
        !(lat >= -90 && lat <= 90 && lon >= -180 && lon <= 180) ||
        !(speed_mps > 0 && speed_mps <= car_config.max_wheel_speed_mps) ||
        !isfinite(car_config.arrival_radius_m) || car_config.arrival_radius_m <= 0)
        return false;
    target_lat = lat;
    target_lon = lon;
    cruise_speed = speed_mps;
    turning = settling = false;
    return true;
}

Nav_Result Nav_Update(Gps_Fix fix, uint32_t now, Wheel_Speeds *speeds)
{
    double lat1, lat2, dlon, s1, s2, a, distance;
    float current, bearing, error;

    *speeds = (Wheel_Speeds){0};
    if (!fix.valid || !Nav_GetHeading(&current, now))
        return NAV_INVALID;

    lat1 = fix.latitude * RAD;
    lat2 = target_lat * RAD;
    dlon = (target_lon - fix.longitude) * RAD;
    s1 = sin((lat2 - lat1) / 2.0);
    s2 = sin(dlon / 2.0);
    a = s1 * s1 + cos(lat1) * cos(lat2) * s2 * s2;
    distance = 12742000.0 * asin(sqrt(fmin(1.0, fmax(0.0, a))));
    if (distance <= (double)car_config.arrival_radius_m)
        return NAV_ARRIVED;

    bearing = (float)(atan2(sin(dlon) * cos(lat2),
                            cos(lat1) * sin(lat2) - sin(lat1) * cos(lat2) * cos(dlon)) / RAD);
    error = WrapHeading(bearing - current + 180.0f) - 180.0f;
    return Seek(error, (float)distance, now, speeds, false);
}
