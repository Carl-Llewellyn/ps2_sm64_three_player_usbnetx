#include "usb_net.h"

#include <string.h>

#include "sm64.h"
#include "object_list_processor.h"
#include "usb_comm.h"

#if defined(TARGET_PS2) && defined(USE_LIBUSB)
#include <usb.h>
#endif

#ifndef USB_VENDOR_ID
#define USB_VENDOR_ID 0x2E8A
#endif
#ifndef USB_PRODUCT_ID
#define USB_PRODUCT_ID 0x000A
#endif
#ifndef USB_CONFIGURATION
#define USB_CONFIGURATION 1
#endif
#ifndef USB_INTERFACE
#define USB_INTERFACE 0
#endif
#ifndef USB_EP_IN
#define USB_EP_IN 0x81
#endif
#ifndef USB_EP_OUT
#define USB_EP_OUT 0x01
#endif
#ifndef USB_TIMEOUT_MS
#define USB_TIMEOUT_MS 0
#endif

#define USB_POS_PACKET_SIZE 12
#define USB_POS_MIN -8000.0f
#define USB_POS_MAX 8000.0f

f32 read_usb_posX = 0.0f;
f32 read_usb_posY = 0.0f;
f32 read_usb_posZ = 0.0f;

static f32 sLastValidPosX = 0.0f;
static f32 sLastValidPosY = 0.0f;
static f32 sLastValidPosZ = 0.0f;

static void *sUsbHandle;
static s32 sUsbReady;
static s32 sUsbInitAttempted;
static u16 sUsbRetryTimer;

void incoming_usb_pos(f32 *x, f32 *y, f32 *z) {
    *x = read_usb_posX;
    *y = read_usb_posY;
    *z = read_usb_posZ;
}

static void usb_update_remote_pos(const u8 *data) {
    f32 pos[3];

    memcpy(pos, data, sizeof(pos));

    if (pos[0] > USB_POS_MIN && pos[0] < USB_POS_MAX) {
        sLastValidPosX = pos[0];
    }
    if (pos[1] > USB_POS_MIN && pos[1] < USB_POS_MAX) {
        sLastValidPosY = pos[1];
    }
    if (pos[2] > USB_POS_MIN && pos[2] < USB_POS_MAX) {
        sLastValidPosZ = pos[2];
    }

    read_usb_posX = sLastValidPosX;
    read_usb_posY = sLastValidPosY;
    read_usb_posZ = sLastValidPosZ;
}

static s32 usb_transport_init(void) {
#if defined(TARGET_PS2) && defined(USE_LIBUSB)
    struct usb_bus *bus;
    struct usb_device *dev;

    usb_init();
    usb_find_busses();
    usb_find_devices();

    for (bus = usb_get_busses(); bus != NULL; bus = bus->next) {
        for (dev = bus->devices; dev != NULL; dev = dev->next) {
            if (dev->descriptor.idVendor != USB_VENDOR_ID
                || dev->descriptor.idProduct != USB_PRODUCT_ID) {
                continue;
            }

            sUsbHandle = usb_open(dev);
            if (sUsbHandle == NULL) {
                continue;
            }

            usb_set_configuration(sUsbHandle, USB_CONFIGURATION);
            usb_claim_interface(sUsbHandle, USB_INTERFACE);
            sUsbReady = TRUE;
            return TRUE;
        }
    }
#endif

    return FALSE;
}

static s32 usb_transport_read(u8 *buf, s32 len) {
#if defined(TARGET_PS2) && defined(USE_LIBUSB)
    if (!sUsbReady) {
        return 0;
    }
    return usb_bulk_read((usb_dev_handle *) sUsbHandle, USB_EP_IN, (char *) buf, len, USB_TIMEOUT_MS);
#else
    (void) buf;
    (void) len;
    return 0;
#endif
}

static s32 usb_transport_write(const u8 *buf, s32 len) {
#if defined(TARGET_PS2) && defined(USE_LIBUSB)
    if (!sUsbReady) {
        return 0;
    }
    return usb_bulk_write((usb_dev_handle *) sUsbHandle, USB_EP_OUT, (const char *) buf, len, USB_TIMEOUT_MS);
#else
    (void) buf;
    (void) len;
    return 0;
#endif
}

void usb_update(void) {
    u8 rx_buf[128];
    s32 rx_len;

    if (!sUsbInitAttempted) {
        sUsbInitAttempted = TRUE;
        usb_comm_reset();
        sUsbRetryTimer = 60;
    }

    if (!sUsbReady) {
        if (++sUsbRetryTimer >= 60) {
            sUsbRetryTimer = 0;
            usb_transport_init();
        }
        return;
    }

    if (gMarioObject == NULL) {
        return;
    }

    {
        f32 pos[3];
        pos[0] = gMarioObject->oPosX;
        pos[1] = gMarioObject->oPosY;
        pos[2] = gMarioObject->oPosZ;
        usb_transport_write((const u8 *) pos, (s32) sizeof(pos));
    }

    rx_len = usb_transport_read(rx_buf, (s32) sizeof(rx_buf));
    if (rx_len <= 0) {
        return;
    }

    if (rx_len >= USB_COMM_HEADER_SIZE
        && rx_buf[0] == USB_COMM_SYNC0
        && rx_buf[1] == USB_COMM_SYNC1) {
        usb_comm_parse_and_apply(rx_buf, (u16) rx_len);
        return;
    }

    if (rx_len == USB_POS_PACKET_SIZE) {
        usb_update_remote_pos(rx_buf);
    }
}
