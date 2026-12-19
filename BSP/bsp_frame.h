#ifndef BSP_FRAME_H
#define BSP_FRAME_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct {
    char text[192];
    size_t length;
    bool active;
} Frame_Reader;

/* The returned payload is valid until the next byte is processed. */
char *Frame_Receive(Frame_Reader *reader, uint8_t byte);
uint8_t Frame_Checksum(const char *payload);
bool Frame_Number(const char *field, double min, double max, double *value);
size_t Frame_Fields(char *payload, char **fields, size_t capacity);

#endif
