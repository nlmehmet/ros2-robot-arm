#include "usb_cdc.h"

#include <string.h>
#include <libopencm3/usb/cdc.h>
#include <libopencm3/usb/usbd.h>

#ifndef USB_VID
#define USB_VID 0x1209
#endif
#ifndef USB_PID
#define USB_PID 0x0001
#endif

enum { CDC_CONTROL = 0, CDC_DATA = 1, EP_OUT = 0x01, EP_IN = 0x82, EP_NOTIFY = 0x83, BULK_SIZE = 64 };

static const struct usb_device_descriptor device_descriptor = {
    .bLength = USB_DT_DEVICE_SIZE,
    .bDescriptorType = USB_DT_DEVICE,
    .bcdUSB = 0x0200,
    .bDeviceClass = USB_CLASS_CDC,
    .bDeviceSubClass = USB_CDC_SUBCLASS_ACM,
    .bMaxPacketSize0 = 64,
    .idVendor = USB_VID,
    .idProduct = USB_PID,
    .bcdDevice = 0x0100,
    .iProduct = 1,
    .bNumConfigurations = 1,
};

static const struct {
    struct usb_cdc_header_descriptor header;
    struct usb_cdc_call_management_descriptor call_management;
    struct usb_cdc_acm_descriptor acm;
    struct usb_cdc_union_descriptor interfaces;
} __attribute__((packed)) cdc_descriptors = {
    .header = {sizeof(struct usb_cdc_header_descriptor), CS_INTERFACE, USB_CDC_TYPE_HEADER, 0x0110},
    .call_management = {sizeof(struct usb_cdc_call_management_descriptor), CS_INTERFACE,
                        USB_CDC_TYPE_CALL_MANAGEMENT, 0, CDC_DATA},
    .acm = {sizeof(struct usb_cdc_acm_descriptor), CS_INTERFACE, USB_CDC_TYPE_ACM, 0x02},
    .interfaces = {sizeof(struct usb_cdc_union_descriptor), CS_INTERFACE, USB_CDC_TYPE_UNION,
                   CDC_CONTROL, CDC_DATA},
};

static const struct usb_endpoint_descriptor notification_endpoint = {
    .bLength = USB_DT_ENDPOINT_SIZE, .bDescriptorType = USB_DT_ENDPOINT,
    .bEndpointAddress = EP_NOTIFY, .bmAttributes = USB_ENDPOINT_ATTR_INTERRUPT,
    .wMaxPacketSize = 16, .bInterval = 16,
};

static const struct usb_endpoint_descriptor data_endpoints[] = {
    {
        .bLength = USB_DT_ENDPOINT_SIZE, .bDescriptorType = USB_DT_ENDPOINT,
        .bEndpointAddress = EP_OUT, .bmAttributes = USB_ENDPOINT_ATTR_BULK,
        .wMaxPacketSize = BULK_SIZE,
    },
    {
        .bLength = USB_DT_ENDPOINT_SIZE, .bDescriptorType = USB_DT_ENDPOINT,
        .bEndpointAddress = EP_IN, .bmAttributes = USB_ENDPOINT_ATTR_BULK,
        .wMaxPacketSize = BULK_SIZE,
    },
};

static const struct usb_interface_descriptor control_interface = {
    .bLength = USB_DT_INTERFACE_SIZE, .bDescriptorType = USB_DT_INTERFACE,
    .bInterfaceNumber = CDC_CONTROL, .bNumEndpoints = 1,
    .bInterfaceClass = USB_CLASS_CDC, .bInterfaceSubClass = USB_CDC_SUBCLASS_ACM,
    .endpoint = &notification_endpoint, .extra = &cdc_descriptors,
    .extralen = sizeof cdc_descriptors,
};

static const struct usb_interface_descriptor data_interface = {
    .bLength = USB_DT_INTERFACE_SIZE, .bDescriptorType = USB_DT_INTERFACE,
    .bInterfaceNumber = CDC_DATA, .bNumEndpoints = 2,
    .bInterfaceClass = USB_CLASS_DATA, .endpoint = data_endpoints,
};

static const struct usb_interface interfaces[] = {
    {.num_altsetting = 1, .altsetting = &control_interface},
    {.num_altsetting = 1, .altsetting = &data_interface},
};

static const struct usb_config_descriptor config_descriptor = {
    .bLength = USB_DT_CONFIGURATION_SIZE, .bDescriptorType = USB_DT_CONFIGURATION,
    .bNumInterfaces = 2, .bConfigurationValue = 1, .bmAttributes = 0x80,
    .bMaxPower = 50, .interface = interfaces,
};

static const char *const strings[] = {"STM32 Joystick"};
static uint8_t control_buffer[128] __attribute__((aligned(2)));
static const struct usb_cdc_line_coding default_line_coding = {115200, 0, 0, 8};
static struct usb_cdc_line_coding line_coding;
static usbd_device *device;
static bool configured, dtr, suspended;

static enum usbd_request_return_codes control_request(
    usbd_device *dev, struct usb_setup_data *request, uint8_t **buffer, uint16_t *length,
    usbd_control_complete_callback *complete)
{
    (void)dev;
    (void)complete;
    if (request->wIndex != CDC_CONTROL) {
        return USBD_REQ_NOTSUPP;
    }
    const bool input = (request->bmRequestType & USB_REQ_TYPE_DIRECTION) != 0;
    switch (request->bRequest) {
    case USB_CDC_REQ_SET_CONTROL_LINE_STATE:
        if (!input && request->wLength == 0) {
            dtr = (request->wValue & 1) != 0;
            return USBD_REQ_HANDLED;
        }
        break;
    case USB_CDC_REQ_SET_LINE_CODING:
        if (!input && *length == sizeof line_coding && request->wValue == 0) {
            memcpy(&line_coding, *buffer, sizeof line_coding);
            return USBD_REQ_HANDLED;
        }
        break;
    case USB_CDC_REQ_GET_LINE_CODING:
        if (input && request->wValue == 0) {
            if (*length > sizeof line_coding) {
                *length = sizeof line_coding;
            }
            memcpy(*buffer, &line_coding, *length);
            return USBD_REQ_HANDLED;
        }
        break;
    }
    return USBD_REQ_NOTSUPP;
}

static void discard_out(usbd_device *dev, uint8_t endpoint)
{
    uint8_t data[BULK_SIZE] __attribute__((aligned(2)));
    usbd_ep_read_packet(dev, endpoint, data, sizeof data);
}

static void configure(usbd_device *dev, uint16_t value)
{
    configured = value == 1;
    dtr = false;
    if (!configured) {
        return;
    }
    usbd_ep_setup(dev, EP_NOTIFY, USB_ENDPOINT_ATTR_INTERRUPT, 16, NULL);
    usbd_ep_setup(dev, EP_OUT, USB_ENDPOINT_ATTR_BULK, BULK_SIZE, discard_out);
    usbd_ep_setup(dev, EP_IN, USB_ENDPOINT_ATTR_BULK, BULK_SIZE, NULL);
    usbd_register_control_callback(dev, USB_REQ_TYPE_CLASS | USB_REQ_TYPE_INTERFACE,
                                  USB_REQ_TYPE_TYPE | USB_REQ_TYPE_RECIPIENT, control_request);
}

static void reset(void)
{
    configured = false;
    dtr = false;
    suspended = false;
    line_coding = default_line_coding;
}

static void suspend(void)
{
    suspended = true;
}

static void resume(void)
{
    suspended = false;
}

void usb_cdc_init(void)
{
    reset();
    device = usbd_init(&st_usbfs_v1_usb_driver, &device_descriptor, &config_descriptor,
                       strings, sizeof strings / sizeof strings[0], control_buffer,
                       sizeof control_buffer);
    usbd_register_set_config_callback(device, configure);
    usbd_register_reset_callback(device, reset);
    usbd_register_suspend_callback(device, suspend);
    usbd_register_resume_callback(device, resume);
}

void usb_cdc_poll(void)
{
    usbd_poll(device);
}

bool usb_cdc_open(void)
{
    return configured && dtr && !suspended;
}

bool usb_cdc_send(const uint8_t *data, size_t length)
{
    return usb_cdc_open() && length > 0 && length <= BULK_SIZE &&
           usbd_ep_write_packet(device, EP_IN, data, length) == length;
}
