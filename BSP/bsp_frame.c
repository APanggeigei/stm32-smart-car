#include "bsp_frame.h"
#include <stdlib.h>
#include <string.h>

static int HexDigit(char value)
{
    if (value >= '0' && value <= '9')
        return value - '0';
    if (value >= 'A' && value <= 'F')
        return value - 'A' + 10;
    if (value >= 'a' && value <= 'f')
        return value - 'a' + 10;
    return -1;
}

uint8_t Frame_Checksum(const char *payload)
{
    uint8_t checksum = 0;
    while (*payload)
        checksum ^= (uint8_t)*payload++;
    return checksum;
}

char *Frame_Receive(Frame_Reader *reader, uint8_t byte)
{
    if (byte == '$') {
        reader->length = 0;
        reader->active = true;
    } else if (reader->active && (byte == '\r' || byte == '\n')) {
        char *star;
        int hi, lo;
        reader->active = false;
        reader->text[reader->length] = '\0';
        star = strchr(reader->text, '*');
        if (!star || strlen(star) != 3u)
            return NULL;
        hi = HexDigit(star[1]);
        lo = HexDigit(star[2]);
        *star = '\0';
        if (hi >= 0 && lo >= 0 && Frame_Checksum(reader->text) == (hi * 16 + lo))
            return reader->text;
    } else if (reader->active) {
        if (byte < ' ' || byte > '~' || reader->length >= sizeof(reader->text) - 1u)
            reader->active = false;
        else
            reader->text[reader->length++] = (char)byte;
    }
    return NULL;
}

bool Frame_Number(const char *field, double min, double max, double *value)
{
    char *end;
    double v;
    if ((*field < '0' || *field > '9') && *field != '-' && *field != '+' && *field != '.')
        return false;
    v = strtod(field, &end);
    if (end == field || *end || !(v >= min && v <= max))
        return false;
    *value = v;
    return true;
}

size_t Frame_Fields(char *payload, char **fields, size_t capacity)
{
    size_t count = 0;
    while (count < capacity) {
        char *comma = strchr(payload, ',');
        fields[count++] = payload;
        if (!comma)
            return count;
        *comma = '\0';
        payload = comma + 1;
    }
    return 0;
}
