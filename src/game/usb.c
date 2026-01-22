#include <types.h>
#include "game_init.h"

#include <kernel.h>
#include <sifrpc.h>
#include <stdio.h>
#include <string.h>

#include "cdc_bridge.h"
#include "print.h"

#include "usb_comm.h"
#include "sm64_usb_protocol.h"
#include "object_list_processor.h"
#include "level_update.h"
#include <delaythread.h>
#include <loadfile.h>
#define RPC_PKT_SIZE 320

// debug overlay 
static char gBuf[32];
int bind = 0;
int cdc_ret = -1;
int write_err = -1;
int last_written = -1;
static u8 sLastTxHeader[4];

static void print_int(const char *prefix, int val, int x, int y) {
    snprintf(gBuf, sizeof(gBuf), "%s %d", prefix, val);
    print_text(x, y, gBuf);
}

//cdc rpc buffs
typedef struct { char buffer[RPC_PKT_SIZE]; } CdcRpcBuffer;

static SifRpcClientData_t sCdcRpc __attribute__((aligned(64)));
static CdcRpcBuffer sRpcSend __attribute__((aligned(64)));
static CdcRpcBuffer sRpcRecv __attribute__((aligned(64)));

extern unsigned int size_cdc_bridge_irx;
extern unsigned char cdc_bridge_irx[] __attribute__((aligned(16)));

//writing endian helpers
static inline void write_be16(u8 *p, u16 v) {
    p[0] = (u8)(v >> 8);
    p[1] = (u8)(v);
}

static inline void write_be32(u8 *p, u32 v) {
    p[0] = (u8)(v >> 24);
    p[1] = (u8)(v >> 16);
    p[2] = (u8)(v >> 8);
    p[3] = (u8)(v);
}

static inline void write_be_f32(u8 *p, f32 v) {
    union {
        f32 f;
        u32 u;
    } u;
    u.f = v;
    write_be32(p, u.u);
}

// bind the cdc rpc. The timer might be overkill but I think it's required as it can take a bit of time for the IOP to spin up the irx modules.
static int bind_cdc_rpc(void) {
    int retries = 100;
    while (retries-- > 0) {
        if (sceSifBindRpc(&sCdcRpc, CDC_BRIDGE_RPC_ID, 0) >= 0 && sCdcRpc.server != NULL) {
            return 1;
        }
        DelayThread(10000);
    }
    return 0;
}

static int load_irx(const void *buf, unsigned int size) {
    int modres = 0;
    return SifExecModuleBuffer((void*)buf, size, 0, NULL, &modres); // <0 error, >=0 module id
}

//read and write cdc usb
static int cdc_read(void *data, u32 len) {
    if (!data || len == 0) return 0;

    u32 read_len = (len > CDC_RPC_MAX_DATA) ? CDC_RPC_MAX_DATA : len;

    CdcRpcPacket *pkt = (CdcRpcPacket *)&sRpcSend;
    pkt->len = read_len;

    int rc = sceSifCallRpc(&sCdcRpc, CDC_CMD_READ, 0,
                           &sRpcSend, RPC_PKT_SIZE,
                           &sRpcRecv, RPC_PKT_SIZE,
                           NULL, NULL);
    if (rc < 0) return 0;

    CdcRpcPacket *out = (CdcRpcPacket *)UNCACHED_SEG(&sRpcRecv);
    if (out->len == 0) return 0;

    if (out->len > read_len) out->len = read_len;
    memcpy(data, out->data, out->len);
    return (int)out->len;
}

static int cdc_write(const void *data, u32 len) {
    if (!bind) { write_err = -2; last_written = 0; return 0; }
    if (!data || len == 0) { write_err = -3; last_written = 0; return 0; }

    u32 send_len = (len > CDC_RPC_MAX_DATA) ? CDC_RPC_MAX_DATA : len;

    CdcRpcPacket *pkt = (CdcRpcPacket *)UNCACHED_SEG(&sRpcSend);
    CdcRpcPacket *out = (CdcRpcPacket *)UNCACHED_SEG(&sRpcRecv);

    pkt->len = send_len;
    memcpy(pkt->data, data, send_len);

    FlushCache(0);

    int rc = sceSifCallRpc(&sCdcRpc, CDC_CMD_WRITE, 0,
                           pkt, RPC_PKT_SIZE,
                           out, RPC_PKT_SIZE,
                           NULL, NULL);
    if (rc < 0) {
        write_err = rc;
        last_written = 0;
        return 0;
    }

    write_err = 0;
    last_written = (int)out->len;
    return last_written;
}

// read usb data and push it to the usb header
static void usb_poll_rx(void) {
    if (!bind) return;

    u8 rx_buf[CDC_RPC_MAX_DATA];
    int rx_len = cdc_read(rx_buf, sizeof(rx_buf));
    if (rx_len > 0) {
        usb_comm_consume_bytes(rx_buf, (u32)rx_len);
    }
}

// send our state over the usb
static void usb_send_p1_state(const struct Controller *c, const struct MarioState *mstate) {
    int i = 0;
    if (!c || !mstate) return;

    u8 raw[SM64_USB_PACKET_SIZE];
    memset(raw, 0, sizeof(raw));
    
    raw[0] = SM64_USB_SYNC0;
    raw[1] = SM64_USB_SYNC1;
    raw[2] = SM64_USB_VERSION;
    raw[3] = 0xFF;

    write_be_f32(&raw[4],  mstate->pos[0]);
    write_be_f32(&raw[8],  mstate->pos[1]);
    write_be_f32(&raw[12], mstate->pos[2]);

    write_be16(&raw[16], (u16)c->buttonDown);
    raw[18] = (u8)c->rawStickX;
    raw[19] = (u8)c->rawStickY;

    (void)cdc_write(raw, SM64_USB_PACKET_SIZE);
}

// this is called from game_init. It has a specific order that you need to follow to load the modules. Unless you want to shoot yourself.
void usb_init(void) {
    memset(&sCdcRpc, 0, sizeof(sCdcRpc));
    memset(&sRpcSend, 0, sizeof(sRpcSend));
    memset(&sRpcRecv, 0, sizeof(sRpcRecv));

    cdc_ret = load_irx(cdc_bridge_irx, size_cdc_bridge_irx);
    bind = bind_cdc_rpc();
}

void usb_update(void) {
    if (gCurrLevelNum == LEVEL_NONE || gMarioObject == NULL) {
        return;
    }
    print_int("Bound: ", bind, 0, 0);
    print_int("last_written: ", last_written, 0, 20);
    print_int("write_err: ", write_err, 0, 40);
    //print_int("cdc_ret: ", cdc_ret, 0, 60);
    //print_int("vers: ", 1, 0, 90);
    usb_poll_rx();
    usb_comm_apply_remote_inputs();
    usb_send_p1_state(&gControllers[0], &gMarioStates[0]);
}
