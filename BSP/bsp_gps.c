#include "bsp_gps.h"
#include "bsp_frame.h"
#include "bsp_uart.h"
#include <string.h>

#define GPS_MAX_AGE_MS 2500u

static Frame_Reader reader;
static Gps_Fix fix;
static Gps_Diagnostics diagnostics = {.satellites_used = -1};
static uint32_t last_gga;

Gps_Diagnostics Gps_GetDiagnostics(uint32_t now_ms)
{
    if (now_ms - last_gga >= GPS_MAX_AGE_MS)
        diagnostics.satellites_used = -1;
    return diagnostics;
}

static bool Coordinate(const char *field, const char *hemisphere,
                       bool latitude, double *coordinate)
{
    unsigned limit = latitude ? 90u : 180u;
    unsigned degrees;
    double n, minutes;
    char positive = latitude ? 'N' : 'E';
    char negative = latitude ? 'S' : 'W';

    if (!Frame_Number(field, 0, limit * 100u, &n) ||
        (*hemisphere != positive && *hemisphere != negative) || hemisphere[1])
        return false;
    degrees = (unsigned)(n / 100.0);
    minutes = n - degrees * 100.0;
    if (minutes >= 60.0)
        return false;
    *coordinate = (degrees + minutes / 60.0) * (*hemisphere == negative ? -1 : 1);
    return true;
}

bool Gps_Init(uint32_t baud)
{
    return Uart_Init(UART_GPS, baud);
}

void Gps_Poll(uint32_t now_ms)
{
    uint8_t byte;
    if (Uart_DiscardOnError(UART_GPS)) {
        reader.active = false;
        fix.valid = false;
    }

    for (unsigned i = 0; i < 96u && Uart_Read(UART_GPS, &byte); ++i) {
        char *payload = Frame_Receive(&reader, byte);
        char *fields[16];
        double speed, course;
        const char *id;
        size_t count;
        diagnostics.bytes++;
        /* Count checksummed sentences before splitting long GSV messages. */
        if (!payload || payload[0] != 'G' || strcspn(payload, ",") != 5u || payload[5] != ',')
            continue;
        diagnostics.sentences++;
        count = Frame_Fields(payload, fields, 16);
        if (count == 0)
            continue;
        id = fields[0];
        if (strcmp(id + 2, "GGA") == 0 && count >= 8u) {
            const char *used = fields[7];
            size_t digits = strspn(used, "0123456789");
            if (digits >= 1u && digits <= 2u && !used[digits]) {
                diagnostics.satellites_used = used[0] - '0';
                if (digits == 2u)
                    diagnostics.satellites_used = diagnostics.satellites_used * 10 + (used[1] - '0');
                last_gga = now_ms;
            }
        }
        if (strcmp(id + 2, "RMC") != 0)
            continue;
        fix.valid = count >= 9u && strcmp(fields[2], "A") == 0 &&
                    Coordinate(fields[3], fields[4], true, &fix.latitude) &&
                    Coordinate(fields[5], fields[6], false, &fix.longitude);
        if (!fix.valid)
            continue;
        fix.speed_mps = Frame_Number(fields[7], 0, 2000, &speed) ?
                        (float)(speed * 0.514444) : 0.0f;
        fix.course_valid = Frame_Number(fields[8], 0, 360, &course);
        fix.course_deg = fix.course_valid ? (float)course : 0.0f;
        fix.time_ms = now_ms;
    }
}

Gps_Fix Gps_GetFix(uint32_t now_ms)
{
    Gps_Fix snapshot = fix;
    snapshot.valid = fix.valid && now_ms - fix.time_ms < GPS_MAX_AGE_MS;
    return snapshot;
}
