#include "usb_net.h"

#include <string.h>

#include "game_init.h"
#include "level_update.h"
#include "macros.h"
#include "sm64_usb_protocol.h"
#include "sm64_usb_rpc.h"
#include "usb_comm.h"

#ifdef TARGET_PS2
#include <PR/os_cont.h>
#include <delaythread.h>
#include <kernel.h>
#include <loadfile.h>
#include <sifrpc.h>
#endif
#include "print.h"

#ifndef USB_STAGE
/* 0 = disabled, 1 = enable only, 2 = init rpc/loadfile, 3 = load modules, 4 = bind, 5 = full threads */
#define USB_STAGE 3
#endif

#ifdef TARGET_PS2
#define RPC_PKT_SIZE 320
#define USB_TX_INTERVAL_US 16000

typedef struct {
    u16 buttons;
    s8 stick_x;
    s8 stick_y;
    s32 x;
    s32 y;
    s32 z;
} Sm64UsbLocalState;

typedef struct {
    char buffer[RPC_PKT_SIZE];
} Sm64UsbRpcBuffer;

static SifRpcClientData_t sUsbRpc __attribute__((aligned(64)));
static Sm64UsbRpcBuffer sRpcSend __attribute__((aligned(64)));
static Sm64UsbRpcBuffer sRpcRecv __attribute__((aligned(64)));

static int sUsbInitialized = 0;
static int sModulesLoaded = 0;
static int sRpcBound = 0;
static int sBindSema = -1;
static int sLocalSema = -1;
static int sRxThreadId = -1;
static int sTxThreadId = -1;
static int sUsbEnabled = 0;
static int sUsbShowOverlay = 0;
static int sUsbOverlayLatch = 0;
static int sRpcSema = -1;
static int sUsbCoreInited = 0;
static int sUsbModulesLoaded = 0;
static int sUsbModulesState = 0;
static int sLoadThreadId = -1;
static int sUsbdRet = 0;
static int sSm64UsbRet = 0;

static volatile u32 sUsbRxBytes = 0;
static volatile u32 sUsbTxBytes = 0;
static volatile u32 sUsbRxPackets = 0;

static Sm64UsbLocalState sLocalState;
static u8 sRxStack[0x2000] __attribute__((aligned(16)));
static u8 sTxStack[0x2000] __attribute__((aligned(16)));
static u8 sLoadStack[0x2000] __attribute__((aligned(16)));

static int load_module(const char *path) {
    return SifLoadModule(path, 0, NULL);
}

static int load_with_fallback(const char **path, const char *alt1, const char *alt2) {
    int ret = load_module(*path);
    if (ret >= 0) {
        return ret;
    }
    *path = alt1;
    ret = load_module(*path);
    if (ret >= 0 || alt2 == NULL) {
        return ret;
    }
    *path = alt2;
    return load_module(*path);
}

static void usb_do_load_modules(void) {
    const char *usbd_path = "rom0:USBD";
    const char *sm64_usb_path = "mass:/sm64_usb.irx";

    if (sModulesLoaded) {
        return;
    }

    sUsbdRet = load_with_fallback(&usbd_path, "mass:/usbd.irx", "host:/usbd.irx");
    sSm64UsbRet = load_with_fallback(&sm64_usb_path, "host:/sm64_usb.irx", NULL);

    sModulesLoaded = 1;
    sUsbModulesLoaded = 1;
}

static void usb_load_thread(void *arg) {
    (void)arg;
    usb_do_load_modules();
    sUsbModulesState = 2;
    ExitDeleteThread();
}

static void usb_start_module_loader(void) {
    ee_thread_t param;

    if (sUsbModulesState != 0 || sLoadThreadId >= 0) {
        return;
    }

    memset(&param, 0, sizeof(param));
    param.func = usb_load_thread;
    param.stack = sLoadStack;
    param.stack_size = sizeof(sLoadStack);
    param.gp_reg = NULL;
    param.initial_priority = 42;
    sLoadThreadId = CreateThread(&param);
    if (sLoadThreadId >= 0) {
        sUsbModulesState = 1;
        StartThread(sLoadThreadId, NULL);
    }
}

static int usb_try_bind(void) {
    int bound = 0;

    if (sRpcBound) {
        return 1;
    }

    if (sBindSema >= 0) {
        WaitSema(sBindSema);
    }

    if (!sRpcBound) {
        if (sceSifBindRpc(&sUsbRpc, SM64_USB_RPC_ID, 0) >= 0 && sUsbRpc.server != NULL) {
            sRpcBound = 1;
            bound = 1;
        }
    }

    if (sBindSema >= 0) {
        SignalSema(sBindSema);
    }

    return bound;
}

static int usb_rpc_read(void *data, u32 len) {
    Sm64UsbRpcPacket *pkt;
    Sm64UsbRpcPacket *out;
    u32 read_len = len;

    if (!data || len == 0) {
        return 0;
    }

    if (read_len > SM64_USB_RPC_MAX_DATA) {
        read_len = SM64_USB_RPC_MAX_DATA;
    }

    pkt = (Sm64UsbRpcPacket *)&sRpcSend;
    pkt->len = read_len;

    if (sRpcSema >= 0) {
        WaitSema(sRpcSema);
    }
    if (sceSifCallRpc(&sUsbRpc, SM64_USB_CMD_READ, 0,
                      &sRpcSend, RPC_PKT_SIZE,
                      &sRpcRecv, RPC_PKT_SIZE,
                      NULL, NULL) < 0) {
        if (sRpcSema >= 0) {
            SignalSema(sRpcSema);
        }
        return 0;
    }

    out = (Sm64UsbRpcPacket *)UNCACHED_SEG(&sRpcRecv);
    if (out->len == 0) {
        if (sRpcSema >= 0) {
            SignalSema(sRpcSema);
        }
        return 0;
    }

    if (out->len > read_len) {
        out->len = read_len;
    }
    memcpy(data, out->data, out->len);
    if (sRpcSema >= 0) {
        SignalSema(sRpcSema);
    }
    return (int)out->len;
}

static int usb_rpc_write(const void *data, u32 len) {
    Sm64UsbRpcPacket *pkt;
    Sm64UsbRpcPacket *out;
    u32 send_len = len;

    if (!data || len == 0) {
        return 0;
    }

    if (send_len > SM64_USB_RPC_MAX_DATA) {
        send_len = SM64_USB_RPC_MAX_DATA;
    }

    pkt = (Sm64UsbRpcPacket *)&sRpcSend;
    pkt->len = send_len;
    memcpy(pkt->data, data, send_len);

    if (sRpcSema >= 0) {
        WaitSema(sRpcSema);
    }
    if (sceSifCallRpc(&sUsbRpc, SM64_USB_CMD_WRITE, 0,
                      &sRpcSend, RPC_PKT_SIZE,
                      &sRpcRecv, RPC_PKT_SIZE,
                      NULL, NULL) < 0) {
        if (sRpcSema >= 0) {
            SignalSema(sRpcSema);
        }
        return 0;
    }

    out = (Sm64UsbRpcPacket *)UNCACHED_SEG(&sRpcRecv);
    if (sRpcSema >= 0) {
        SignalSema(sRpcSema);
    }
    return (int)out->len;
}

static void usb_update_local_state(void) {
    if (sLocalSema >= 0) {
        WaitSema(sLocalSema);
    }

    sLocalState.buttons = gControllers[0].buttonDown;
    sLocalState.stick_x = gControllers[0].rawStickX;
    sLocalState.stick_y = gControllers[0].rawStickY;
    sLocalState.x = (s32)gMarioStates[0].pos[0];
    sLocalState.y = (s32)gMarioStates[0].pos[1];
    sLocalState.z = (s32)gMarioStates[0].pos[2];

    if (sLocalSema >= 0) {
        SignalSema(sLocalSema);
    }
}

static void usb_build_packet(Sm64UsbPacket *pkt) {
    Sm64UsbLocalState local;

    if (sLocalSema >= 0) {
        WaitSema(sLocalSema);
    }
    local = sLocalState;
    if (sLocalSema >= 0) {
        SignalSema(sLocalSema);
    }

    memset(pkt, 0, sizeof(*pkt));
    pkt->sync0 = SM64_USB_SYNC0;
    pkt->sync1 = SM64_USB_SYNC1;
    pkt->version = SM64_USB_VERSION;
    pkt->player_id = 0;
    pkt->x = local.x;
    pkt->y = local.y;
    pkt->z = local.z;
    pkt->buttons = local.buttons;
    pkt->stick_x = local.stick_x;
    pkt->stick_y = local.stick_y;
}

static void usb_rx_thread(void *arg) {
    u8 buf[SM64_USB_RPC_MAX_DATA];

    (void)arg;

    while (1) {
        int read_len;

        if (!usb_try_bind()) {
            DelayThread(10000);
            continue;
        }

        read_len = usb_rpc_read(buf, sizeof(buf));
        if (read_len > 0) {
            usb_comm_consume_bytes(buf, (u32)read_len);
            sUsbRxBytes += (u32)read_len;
            sUsbRxPackets++;
        } else {
            DelayThread(1000);
        }
    }
}

static void usb_tx_thread(void *arg) {
    Sm64UsbPacket pkt;

    (void)arg;

    while (1) {
        if (!usb_try_bind()) {
            DelayThread(10000);
            continue;
        }

        usb_build_packet(&pkt);
        if (usb_rpc_write(&pkt, SM64_USB_PACKET_SIZE) > 0) {
            sUsbTxBytes += (u32)SM64_USB_PACKET_SIZE;
        }

        DelayThread(USB_TX_INTERVAL_US);
    }
}

static void usb_start_threads(void) {
    ee_thread_t param;

    if (sRxThreadId >= 0 || sTxThreadId >= 0) {
        return;
    }

    memset(&param, 0, sizeof(param));
    param.func = usb_rx_thread;
    param.stack = sRxStack;
    param.stack_size = sizeof(sRxStack);
    param.gp_reg = NULL;
    param.initial_priority = 40;
    sRxThreadId = CreateThread(&param);

    param.func = usb_tx_thread;
    param.stack = sTxStack;
    param.stack_size = sizeof(sTxStack);
    param.initial_priority = 41;
    sTxThreadId = CreateThread(&param);

    if (sRxThreadId >= 0) {
        StartThread(sRxThreadId, NULL);
    }
    if (sTxThreadId >= 0) {
        StartThread(sTxThreadId, NULL);
    }
}

static void usb_init(void) {
    ee_sema_t sema;

    if (sUsbInitialized) {
        return;
    }

    if (!sUsbCoreInited) {
        SifInitRpc(0);
        SifLoadFileInit();
        sUsbCoreInited = 1;
    }

    memset(&sUsbRpc, 0, sizeof(sUsbRpc));
    memset(&sRpcSend, 0, sizeof(sRpcSend));
    memset(&sRpcRecv, 0, sizeof(sRpcRecv));
    memset(&sLocalState, 0, sizeof(sLocalState));

    memset(&sema, 0, sizeof(sema));
    sema.init_count = 1;
    sema.max_count = 1;
    sBindSema = CreateSema(&sema);
    sLocalSema = CreateSema(&sema);
    sRpcSema = CreateSema(&sema);

    usb_comm_init();
    usb_start_module_loader();
    usb_start_threads();

    sUsbInitialized = 1;
}
#endif

void usb_update(void) {
#ifdef TARGET_PS2
    if (USB_STAGE == 0) {
        return;
    }

    if (!sUsbEnabled) {
        if (gControllers[0].buttonPressed & D_CBUTTONS) {
            sUsbEnabled = 1;
            sUsbShowOverlay = 1;
        } else {
            return;
        }
    }

    if (gControllers[0].buttonDown & B_BUTTON) {
        if (!sUsbOverlayLatch) {
            sUsbShowOverlay = !sUsbShowOverlay;
            sUsbOverlayLatch = 1;
        }
    } else {
        sUsbOverlayLatch = 0;
    }

    if (USB_STAGE == 1) {
        return;
    }

    if (USB_STAGE == 2) {
        if (!sUsbCoreInited) {
            SifInitRpc(0);
            SifLoadFileInit();
            memset(&sUsbRpc, 0, sizeof(sUsbRpc));
            memset(&sRpcSend, 0, sizeof(sRpcSend));
            memset(&sRpcRecv, 0, sizeof(sRpcRecv));
            sUsbCoreInited = 1;
        }
        return;
    }

    if (USB_STAGE == 3) {
        if (!sUsbInitialized) {
            if (!sUsbCoreInited) {
                SifInitRpc(0);
                SifLoadFileInit();
                sUsbCoreInited = 1;
            }
            usb_comm_init();
            usb_start_module_loader();
            sUsbInitialized = 1;
        }
        return;
    }

    if (USB_STAGE == 4) {
        if (!sUsbInitialized) {
            if (!sUsbCoreInited) {
                SifInitRpc(0);
                SifLoadFileInit();
                sUsbCoreInited = 1;
            }
            memset(&sUsbRpc, 0, sizeof(sUsbRpc));
            memset(&sRpcSend, 0, sizeof(sRpcSend));
            memset(&sRpcRecv, 0, sizeof(sRpcRecv));
            usb_comm_init();
            usb_start_module_loader();
            sUsbInitialized = 1;
        }
        usb_try_bind();
        return;
    }

    if (!sUsbInitialized) {
        usb_init();
    }

    usb_update_local_state();
    usb_comm_apply_remote_inputs();

    return;
#else
    return;
#endif
}

void usb_draw_overlay(void) {
#ifdef TARGET_PS2
    if (!sUsbEnabled || !sUsbShowOverlay) {
        return;
    }

    print_text(20, 20, "USB");
    print_text_fmt_int(20, 34, "STG %d", USB_STAGE);
    print_text_fmt_int(20, 48, "BND %d", sRpcBound);
    print_text_fmt_int(20, 62, "RX %d", (s32)sUsbRxBytes);
    print_text_fmt_int(20, 76, "TX %d", (s32)sUsbTxBytes);
    print_text_fmt_int(20, 90, "PKT %d", (s32)sUsbRxPackets);
    print_text_fmt_int(20, 104, "LD %d", sUsbModulesState);
    print_text_fmt_int(20, 118, "USBD %d", sUsbdRet);
    print_text_fmt_int(20, 132, "IOP %d", sSm64UsbRet);
#else
    return;
#endif
}
