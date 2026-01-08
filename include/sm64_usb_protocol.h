#ifndef SM64_USB_PROTOCOL_H
#define SM64_USB_PROTOCOL_H

#include <PR/ultratypes.h>

#define SM64_USB_SYNC0 0x53 /* 'S' */
#define SM64_USB_SYNC1 0x4D /* 'M' */
#define SM64_USB_VERSION 1
#define SM64_USB_MAX_PLAYERS 4

typedef struct __attribute__((packed)) {
    u8 sync0;
    u8 sync1;
    u8 version;
    u8 player_id;
    s32 x;
    s32 y;
    s32 z;
    u16 buttons;
    s8 stick_x;
    s8 stick_y;
    u8 reserved[3];
} Sm64UsbPacket;

#define SM64_USB_PACKET_SIZE (sizeof(Sm64UsbPacket))

#endif
