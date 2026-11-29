#include "joystick.h"

enum { DEAD_ZONE = 80, CENTER_TOLERANCE = 320, MAX_CENTER_SPREAD = 64, DEBOUNCE_SAMPLES = 8 };

void center_add(struct center_measurement *measurement, uint16_t raw)
{
    if (measurement->count == 0 || raw < measurement->minimum) {
        measurement->minimum = raw;
    }
    if (raw > measurement->maximum) {
        measurement->maximum = raw;
    }
    measurement->sum += raw;
    ++measurement->count;
}

bool center_finish(const struct center_measurement *measurement, struct axis_calibration *axis)
{
    if (measurement->count != CENTER_SAMPLES ||
        measurement->maximum - measurement->minimum > MAX_CENTER_SPREAD) {
        return false;
    }
    const int center = (measurement->sum + CENTER_SAMPLES / 2) / CENTER_SAMPLES;
    if (center < axis->center - CENTER_TOLERANCE || center > axis->center + CENTER_TOLERANCE ||
        center - axis->minimum <= DEAD_ZONE || axis->maximum - center <= DEAD_ZONE) {
        return false;
    }
    axis->center = center;
    return true;
}

int16_t axis_normalize(const struct axis_calibration *axis, uint16_t raw)
{
    const int offset = (int)raw - axis->center;
    const int distance = offset < 0 ? -offset : offset;
    if (distance <= DEAD_ZONE) {
        return 0;
    }
    const int span = offset < 0 ? axis->center - axis->minimum : axis->maximum - axis->center;
    const int magnitude = distance >= span ? 1000 : (distance - DEAD_ZONE) * 1000 / (span - DEAD_ZONE);
    return offset < 0 ? -magnitude : magnitude;
}

bool button_update(struct button_filter *filter, bool pressed)
{
    if (pressed != filter->candidate) {
        filter->candidate = pressed;
        filter->run = 0;
    }
    if (filter->run < DEBOUNCE_SAMPLES && ++filter->run == DEBOUNCE_SAMPLES) {
        filter->released |= !pressed;
        filter->pressed = pressed;
    }
    return filter->released && filter->pressed;
}

static uint16_t crc16(const uint8_t *bytes, size_t count)
{
    uint16_t crc = 0xffff;
    for (size_t i = 0; i < count; ++i) {
        crc ^= (uint16_t)bytes[i] << 8;
        for (unsigned bit = 0; bit < 8; ++bit) {
            crc = (crc << 1) ^ ((crc & 0x8000) ? 0x1021 : 0);
        }
    }
    return crc;
}

static void put_u16(uint8_t *bytes, uint16_t value)
{
    bytes[0] = value;
    bytes[1] = value >> 8;
}

size_t joystick_encode(uint8_t frame[JOYSTICK_FRAME_SIZE], uint32_t sequence,
                       int16_t x, int16_t y, uint16_t buttons)
{
    uint8_t payload[14] = {1, 1};
    put_u16(payload + 2, sequence);
    put_u16(payload + 4, sequence >> 16);
    put_u16(payload + 6, (uint16_t)x);
    put_u16(payload + 8, (uint16_t)y);
    put_u16(payload + 10, buttons);
    put_u16(payload + 12, crc16(payload, 12));

    size_t length = 0;
    frame[length++] = 0x7e;
    for (size_t i = 0; i < sizeof payload; ++i) {
        uint8_t byte = payload[i];
        if (byte == 0x7e || byte == 0x7d) {
            frame[length++] = 0x7d;
            byte ^= 0x20;
        }
        frame[length++] = byte;
    }
    frame[length++] = 0x7e;
    return length;
}
