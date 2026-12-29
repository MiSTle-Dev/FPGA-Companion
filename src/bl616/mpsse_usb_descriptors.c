#include <stdint.h>

#include "usbd_core.h"
#include "usbd_ftdi.h"
#include "usbd_core.h"

#define USB_MS_OS_20_VENDOR_CODE 0x20
#define FTDI_BCD_DEVICE 0x0500U
#define FTDI_BCD_DEVICE_LO (FTDI_BCD_DEVICE & 0xffU)
#define FTDI_BCD_DEVICE_HI ((FTDI_BCD_DEVICE >> 8) & 0xffU)
#define USB_MANUFACTURER_STRING "MiSTle Project"
#define USB_PRODUCT_STRING "FPGA Companion"
#define USB_MANUFACTURER_DESCRIPTOR_LENGTH (2U * sizeof(USB_MANUFACTURER_STRING))
#define USB_PRODUCT_DESCRIPTOR_LENGTH (2U * sizeof(USB_PRODUCT_STRING))

const uint16_t ftdi_eeprom_info[] = 
{
	0x0800, 0x0403, 0x6010, FTDI_BCD_DEVICE, 0x3280, 0x0000, 0x0200, 0x1096,
	0x1aa6, 0x0000, 0x0046, 0x0310, 0x004f, 0x0070, 0x0065, 0x006e,
	0x002d, 0x0045, 0x0043, 0x031a, 0x0055, 0x0053, 0x0042, 0x0020,
	0x0044, 0x0065, 0x0062, 0x0075, 0x0067, 0x0067, 0x0065, 0x0072,
	0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 
	0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 
	0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 
	0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x1027 
};

static const uint8_t cdc_descriptor[] =
{
    ///////////////////////////////////////
    /// device descriptor
    ///////////////////////////////////////
    0x12,                       /* bLength */
    USB_DESCRIPTOR_TYPE_DEVICE, /* bDescriptorType */
    0x10, 0x02,                 /* bcdUSB: USB 2.1 for BOS; device stays FS */
    0x00,                       /* bDeviceClass */
    0x00,                       /* bDeviceSubClass */
    0x00,                       /* bDeviceProtocol */
    0x40,                       /* bMaxPacketSize */
    0x03, 0x04,                 /* idVendor */
    0x10, 0x60,                 /* idProduct */
    FTDI_BCD_DEVICE_LO,
    FTDI_BCD_DEVICE_HI,         /* bcdDevice: known full-speed FT2232C/D */
    0x01,                       /* iManufacturer */
    0x02,                       /* iProduct */
    0x00,                       /* iSerial: no serial number */
    0x01,                       /* bNumConfigurations */

    ///////////////////////////////////////
    /// config descriptor
    ///////////////////////////////////////
    0x09,                              /* bLength */
    USB_DESCRIPTOR_TYPE_CONFIGURATION, /* bDescriptorType */
    0x37, 0x00,                        /* wTotalLength */
    0x02,                              /* bNumInterfaces */
    0x01,                              /* bConfigurationValue */
    0x00,                              /* iConfiguration */
    0x80,                              /* bmAttributes: bus-powered, no remote wakeup */
    0x2d,                              /* bMaxPower */

    ///////////////////////////////////////
    /// interface descriptor
    ///////////////////////////////////////
    0x09,                          /* bLength */
    USB_DESCRIPTOR_TYPE_INTERFACE, /* bDescriptorType */
    0x00,                          /* bInterfaceNumber */
    0x00,                          /* bAlternateSetting */
    0x02,                          /* bNumEndpoints */
    0xff,                          /* bInterfaceClass */
    0xff,                          /* bInterfaceSubClass */
    0xff,                          /* bInterfaceProtocol */
    0x02,                          /* iInterface */

    ///////////////////////////////////////
    /// endpoint descriptor
    ///////////////////////////////////////
    0x07,                         /* bLength */
    USB_DESCRIPTOR_TYPE_ENDPOINT, /* bDescriptorType */
    0x81,                         /* bEndpointAddress */
    0x02,                         /* bmAttributes */
    0x40, 0x00,                   /* wMaxPacketSize */
    0x01,                         /* bInterval */

    ///////////////////////////////////////
    /// endpoint descriptor
    ///////////////////////////////////////
    0x07,                         /* bLength */
    USB_DESCRIPTOR_TYPE_ENDPOINT, /* bDescriptorType */
    0x02,                         /* bEndpointAddress */
    0x02,                         /* bmAttributes */
    0x40, 0x00,                   /* wMaxPacketSize */
    0x01,                         /* bInterval */

    /* Channel B: dummy UART so that hosts see a complete FT2232 */
    0x09,                          /* bLength */
    USB_DESCRIPTOR_TYPE_INTERFACE, /* bDescriptorType */
    0x01,                          /* bInterfaceNumber */
    0x00,                          /* bAlternateSetting */
    0x02,                          /* bNumEndpoints */
    0xff,                          /* bInterfaceClass */
    0xff,                          /* bInterfaceSubClass */
    0xff,                          /* bInterfaceProtocol */
    0x02,                          /* iInterface */

    0x07,                         /* bLength */
    USB_DESCRIPTOR_TYPE_ENDPOINT, /* bDescriptorType */
    0x83,                         /* bEndpointAddress */
    0x02,                         /* bmAttributes */
    0x40, 0x00,                   /* wMaxPacketSize */
    0x01,                         /* bInterval */

    0x07,                         /* bLength */
    USB_DESCRIPTOR_TYPE_ENDPOINT, /* bDescriptorType */
    0x04,                         /* bEndpointAddress */
    0x02,                         /* bmAttributes */
    0x40, 0x00,                   /* wMaxPacketSize */
    0x01,                         /* bInterval */


    ///////////////////////////////////////
    /// string0 descriptor
    ///////////////////////////////////////
    0x04,                       /* bLength */
    USB_DESCRIPTOR_TYPE_STRING, /* bDescriptorType */
    0x09, 0x04,                 /* wLangID0 */
    ///////////////////////////////////////
    /// string1 descriptor
    ///////////////////////////////////////
    USB_MANUFACTURER_DESCRIPTOR_LENGTH, /* bLength */
    USB_DESCRIPTOR_TYPE_STRING, /* bDescriptorType */
    'M', 0x00, 'i', 0x00, 'S', 0x00, 'T', 0x00,
    'l', 0x00, 'e', 0x00, ' ', 0x00, 'P', 0x00,
    'r', 0x00, 'o', 0x00, 'j', 0x00, 'e', 0x00,
    'c', 0x00, 't', 0x00,
    ///////////////////////////////////////
    /// string2 descriptor
    ///////////////////////////////////////
    USB_PRODUCT_DESCRIPTOR_LENGTH, /* bLength */
    USB_DESCRIPTOR_TYPE_STRING, /* bDescriptorType */
    'F', 0x00, 'P', 0x00, 'G', 0x00, 'A', 0x00,
    ' ', 0x00, 'C', 0x00, 'o', 0x00, 'm', 0x00,
    'p', 0x00, 'a', 0x00, 'n', 0x00, 'i', 0x00,
    'o', 0x00, 'n', 0x00,
    ///////////////////////////////////////
    /// device qualifier descriptor
    ///////////////////////////////////////
    0x0a,
    USB_DESCRIPTOR_TYPE_DEVICE_QUALIFIER,
    0x00,
    0x00,
    0x00,
    0x00,
    0x00,
    0x40,
    0x01,
    0x00,

    0x00
};

/*
 * Microsoft OS 2.0 descriptors bind the JTAG interface to WinUSB.
 */
static uint8_t bos_descriptor[] = {
    0x05, USB_DESCRIPTOR_TYPE_BINARY_OBJECT_STORE, 0x21, 0x00, 0x01,
    0x1c, USB_DESCRIPTOR_TYPE_DEVICE_CAPABILITY, USB_BOS_CAPABILITY_PLATFORM, 0x00,
    0xd8, 0xdd, 0x60, 0xdf, 0x45, 0x89, 0x4c, 0xc7,
    0x9c, 0xd2, 0x65, 0x9d, 0x9e, 0x64, 0x8a, 0x9f,
    0x00, 0x00, 0x03, 0x06,
    0x2e, 0x00,
    USB_MS_OS_20_VENDOR_CODE,
    0x00
};

static uint8_t ms_os_20_descriptor[] = {
    /* Microsoft OS 2.0 descriptor set header */
    0x0a, 0x00, WINUSB_SET_HEADER_DESCRIPTOR_TYPE, 0x00,
    0x00, 0x00, 0x03, 0x06,
    0x2e, 0x00,

    /* Configuration subset header */
    0x08, 0x00, WINUSB_SUBSET_HEADER_CONFIGURATION_TYPE, 0x00,
    0x00, 0x00, 0x24, 0x00,

    /* Function subset header: interface A (MI_00) only */
    0x08, 0x00, WINUSB_SUBSET_HEADER_FUNCTION_TYPE, 0x00,
    0x00, 0x00, 0x1c, 0x00,

    /* Compatible ID descriptor */
    0x14, 0x00, WINUSB_FEATURE_COMPATIBLE_ID_TYPE, 0x00,
    'W', 'I', 'N', 'U', 'S', 'B', 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
};

static struct usb_bos_descriptor bos_desc = {
    .string = bos_descriptor,
    .string_len = sizeof(bos_descriptor),
};

static struct usb_msosv2_descriptor msosv2_desc = {
    .compat_id = ms_os_20_descriptor,
    .compat_id_len = sizeof(ms_os_20_descriptor),
    .vendor_code = USB_MS_OS_20_VENDOR_CODE,
};

static const uint8_t *device_descriptor_callback(uint8_t speed)
{
    (void)speed;
    return cdc_descriptor;
}

static const uint8_t *config_descriptor_callback(uint8_t speed)
{
    (void)speed;
    return cdc_descriptor + 0x12;
}

static const char *string_descriptor_callback(uint8_t speed, uint8_t index)
{
    static const char *const strings[] = {
        "\x09\x04", USB_MANUFACTURER_STRING, USB_PRODUCT_STRING
    };
    (void)speed;
    return index < sizeof(strings) / sizeof(strings[0]) ? strings[index] : NULL;
}

static const struct usb_descriptor descriptors = {
    .device_descriptor_callback = device_descriptor_callback,
    .config_descriptor_callback = config_descriptor_callback,
    .string_descriptor_callback = string_descriptor_callback,
    .bos_descriptor = &bos_desc,
    .msosv2_descriptor = &msosv2_desc,
};

void usb_descriptors_init(uint8_t busid)
{
    usbd_desc_register(busid, &descriptors);
}
