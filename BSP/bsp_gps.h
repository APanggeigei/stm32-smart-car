#ifndef BSP_GPS_H
#define BSP_GPS_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    double latitude, longitude;
    float speed_mps, course_deg;
    uint32_t time_ms;
    bool valid, course_valid;
} Gps_Fix;

typedef struct {
    uint32_t bytes, sentences;
    int satellites_used; /* -1 when no recent GGA is available */
} Gps_Diagnostics;

Gps_Diagnostics Gps_GetDiagnostics(uint32_t now_ms);

bool Gps_Init(uint32_t baud);
void Gps_Poll(uint32_t now_ms);
Gps_Fix Gps_GetFix(uint32_t now_ms);

#endif
