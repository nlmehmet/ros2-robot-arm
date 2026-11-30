#ifndef FIRMWARE_JOYSTICK_H
#define FIRMWARE_JOYSTICK_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum { JOYSTICK_FRAME_SIZE = 30, CENTER_SAMPLES = 128 };

struct axis_calibration {
    uint16_t minimum, center, maximum;
};

struct center_measurement {
    uint32_t sum;
    uint16_t minimum, maximum, count;
};

struct button_filter {
    uint8_t run;
    bool candidate, pressed, released;
};

void center_add(struct center_measurement *measurement, uint16_t raw);
bool center_finish(const struct center_measurement *measurement, struct axis_calibration *axis);
int16_t axis_normalize(const struct axis_calibration *axis, uint16_t raw);
bool button_update(struct button_filter *filter, bool pressed);

size_t joystick_encode(uint8_t frame[JOYSTICK_FRAME_SIZE], uint32_t sequence,
                       int16_t x, int16_t y, uint16_t buttons);

#ifdef __cplusplus
}
#endif

#endif
