#include "app_communication.h"
#include "app_car.h"
#include "app_navigation.h"
#include "app_tune.h"
#include "bsp_frame.h"
#include "bsp_gps.h"
#include "bsp_uart.h"
#include <stdio.h>
#include <string.h>

static Frame_Reader reader;
static uint32_t frame_start;
#define FRAME_TIMEOUT_MS 100u

bool Communication_Init(uint32_t baud)
{
    return Uart_Init(UART_GROUND, baud);
}

static void Send(const char *payload)
{
    char frame[210];
    int used = snprintf(frame, sizeof frame, "$%s*%02X\r\n",
                        payload, (unsigned)Frame_Checksum(payload));
    if (used > 0 && (size_t)used < sizeof frame)
        Uart_Write(UART_GROUND, frame, (size_t)used);
}

static bool Command(char *line, uint32_t now)
{
    char *fields[5];
    size_t count = Frame_Fields(line, fields, 5);
    double a, b, c, d;
    if (count == 1u && strcmp(line, "TICK") == 0)
        return !Tune_Active() || Tune_Keep(now);
    if (Tune_Active() && !(count == 1u && strcmp(line, "STOP") == 0))
        return false;
    if (count == 2u && strcmp(line, "TUNE") == 0)
        return strcmp(fields[1], "STAND") == 0 && Car_StartTune(now);
    if (count == 5u && (strcmp(line, "GOTO") == 0 || strcmp(line, "LINE5") == 0))
        return Frame_Number(fields[1], 1, 4294967295.0, &a) && (uint32_t)a == a &&
               Frame_Number(fields[2], -1000, 1000, &b) &&
               Frame_Number(fields[3], -1000, 1000, &c) &&
               Frame_Number(fields[4], 0, 100, &d) &&
               Car_LocalTarget((uint32_t)a, (float)b, (float)c, (float)d, now,
                               strcmp(line, "LINE5") == 0);
    if (count == 1u) {
        if (strcmp(line, "STOP") == 0) {
            Car_Stop();
            return true;
        }
        if (strcmp(line, "ARM") == 0)
            return Car_Arm(now);
        if (strcmp(line, "ORIGIN") == 0)
            return Car_Origin(now);
        if (strcmp(line, "KEEP") == 0)
            return Car_KeepAlive(now);
    }
    if (count == 2u && strcmp(line, "HEADING") == 0)
        return Frame_Number(fields[1], 0, 360, &a) && Car_SetHeading((float)a, now);
    if (count == 3u && strcmp(line, "SPEED") == 0)
        return Frame_Number(fields[1], -100, 100, &a) &&
               Frame_Number(fields[2], -100, 100, &b) &&
               Car_SetManual((float)a, (float)b, now);
    if (count == 4u && strcmp(line, "TARGET") == 0)
        return Frame_Number(fields[1], -90, 90, &a) &&
               Frame_Number(fields[2], -180, 180, &b) &&
               Frame_Number(fields[3], 0, 100, &c) &&
               Car_SetTarget(a, b, (float)c, now);
    return false;
}

void Communication_Poll(uint32_t now)
{
    uint8_t byte;
    if (Uart_DiscardOnError(UART_GROUND)) {
        reader.active = false;
        Car_Stop();
        return;
    }
    if (reader.active && now - frame_start >= FRAME_TIMEOUT_MS) {
        reader.active = false;
        Car_Stop();
        Send("ERR");
    }
    for (unsigned i = 0; i < 96u && Uart_Read(UART_GROUND, &byte); ++i) {
        bool active = reader.active;
        if (byte == '$') {
            if (active)
                Car_Stop();
            frame_start = now;
        }
        char *line = Frame_Receive(&reader, byte);
        if (line) {
            bool accepted = Command(line, now);
            if (!accepted)
                Car_Stop();
            if (!accepted || (strcmp(line, "KEEP") != 0 && strcmp(line, "TICK") != 0))
                Send(accepted ? "ACK" : "ERR");
        } else if (active && !reader.active) {
            Car_Stop();
            Send("ERR");
        }
    }
}

void Communication_Telemetry(uint32_t now)
{
    Car_Status status = Car_GetStatus(now);
    char payload[192];
    int used = snprintf(payload, sizeof payload,
                        "TEL,%lu,%u,%u,%u,%ld,%ld,%.3f,%.3f,%u,%.7f,%.7f,%u,%.2f,%.2f,%u,%.2f,%lu",
                        (unsigned long)now, (unsigned)status.ready, (unsigned)status.armed,
                        (unsigned)status.mode, (long)status.left_count, (long)status.right_count,
                        (double)status.speed.left_mps, (double)status.speed.right_mps,
                        (unsigned)status.fix.valid, status.fix.latitude, status.fix.longitude,
                        (unsigned)status.imu_valid, (double)status.imu.roll_deg,
                        (double)status.imu.pitch_deg, (unsigned)status.heading_valid,
                        (double)status.heading_deg, (unsigned long)status.fix.time_ms);
    if (used > 0 && (size_t)used < sizeof payload)
        Send(payload);
    float yaw;
    if (Nav_GetRelativeYaw(&yaw, now)) {
        snprintf(payload, sizeof payload, "YAW,%.2f", (double)yaw);
        Send(payload);
    } else {
        Send("YAW,CAL");
    }
    LocalPose p = Nav_Pose();
    snprintf(payload, sizeof payload, "LOC,%lu,%.4f,%.4f,%.2f,%.4f,%u",
             (unsigned long)(Tune_Active() ? 0u : p.epoch), (double)p.x, (double)p.y,
             (double)p.yaw, (double)car_config.max_wheel_speed_mps, Tune_Status());
    Send(payload);
    static uint32_t last_diagnostics;
    if (now - last_diagnostics >= 1000u) {
        Gps_Diagnostics gps = Gps_GetDiagnostics(now);
        last_diagnostics = now;
        snprintf(payload, sizeof payload, "GPSD,%lu,%lu,%d",
                 (unsigned long)gps.bytes, (unsigned long)gps.sentences, gps.satellites_used);
        Send(payload);
        snprintf(payload, sizeof payload, "DRV,%u,%u",
                 (unsigned)Control_Blockers(), (unsigned)Control_FeedbackFault());
        Send(payload);
    } else {
        const Tune_Diagnostic *d = Tune_LastPulse();
        if (d->phase) {
            snprintf(payload, sizeof payload, "PULSE,%u,%d,%u,%ld,%ld,%lu,%lu,%lu,%lu,X",
                     d->phase, d->pwm, d->pins, (long)d->left,
                     (long)d->right, (unsigned long)d->ms, (unsigned long)d->travel,
                     (unsigned long)d->first_ms, (unsigned long)d->last_ms);
            Send(payload);
        }
    }
}
