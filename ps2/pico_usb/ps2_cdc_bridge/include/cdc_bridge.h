#ifndef CDC_BRIDGE_H
#define CDC_BRIDGE_H

#include <tamtypes.h>

#define CDC_BRIDGE_RPC_ID 0x500C130

#define CDC_CMD_STATUS 0
#define CDC_CMD_READ   1
#define CDC_CMD_WRITE  2

#define CDC_RPC_MAX_DATA 256

typedef struct {
    u32 len;
    u8 data[CDC_RPC_MAX_DATA];
} CdcRpcPacket;

typedef struct {
    u8 ready;
    u8 claimed;
    u8 last_error;
    u8 reserved;
    u16 last_read;
    u16 last_write;
    u16 dev_id;
    u16 reserved2;
} CdcStatus;

#endif
