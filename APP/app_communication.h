#ifndef APP_COMMUNICATION_H
#define APP_COMMUNICATION_H

#include <stdbool.h>
#include <stdint.h>

bool Communication_Init(uint32_t baud);
void Communication_Poll(uint32_t now);
void Communication_Telemetry(uint32_t now);

#endif
