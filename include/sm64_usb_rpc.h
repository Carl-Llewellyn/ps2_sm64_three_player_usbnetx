#ifndef SM64_USB_RPC_H
#define SM64_USB_RPC_H

#include <PR/ultratypes.h>

#define SM64_USB_RPC_ID 0x500C131

#define SM64_USB_CMD_STATUS 0
#define SM64_USB_CMD_READ   1
#define SM64_USB_CMD_WRITE  2

#define SM64_USB_RPC_MAX_DATA 256

typedef struct {
    u32 len;
    u8 data[SM64_USB_RPC_MAX_DATA];
} Sm64UsbRpcPacket;

typedef struct __attribute__((packed)) {
    u8 ready;
    u8 claimed;
    u8 last_error;
    u8 reserved;
    u16 last_read;
    u16 last_write;
    u16 dev_id;
    u16 reserved2;
} Sm64UsbStatus;

#endif
