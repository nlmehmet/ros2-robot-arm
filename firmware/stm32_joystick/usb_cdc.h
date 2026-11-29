#ifndef FIRMWARE_USB_CDC_H
#define FIRMWARE_USB_CDC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

void usb_cdc_init(void);
void usb_cdc_poll(void);
bool usb_cdc_open(void);
bool usb_cdc_send(const uint8_t *data, size_t length);

#endif
