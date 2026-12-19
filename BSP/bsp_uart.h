#ifndef BSP_UART_H
#define BSP_UART_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef enum { UART_GPS, UART_GROUND } Uart_Port;

bool Uart_Init(Uart_Port port, uint32_t baud);
bool Uart_Read(Uart_Port port, uint8_t *byte);
bool Uart_Write(Uart_Port port, const char *data, size_t size);
bool Uart_DiscardOnError(Uart_Port port);

#endif
