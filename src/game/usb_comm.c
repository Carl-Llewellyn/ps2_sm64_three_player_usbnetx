#include "usb_comm.h"

#include <PR/ultratypes.h>
#include <PR/os_cont.h>
#include <string.h>

#include "game_init.h"
#include "macros.h"

#ifdef TARGET_PS2
#include <kernel.h>
#endif

extern void adjust_analog_stick(struct Controller *controller);

typedef struct {
    u8 valid;
    u16 buttons;
    s8 stick_x;
    s8 stick_y;
    s32 x;
    s32 y;
    s32 z;
} Sm64UsbRemoteState;

static Sm64UsbRemoteState sRemoteStates[SM64_USB_MAX_PLAYERS];
static u8 sParseBuf[SM64_USB_PACKET_SIZE];
static u32 sParseIndex = 0;
#ifdef TARGET_PS2
static int sRemoteSema = -1;
#endif

static void usb_comm_update_controller(struct Controller *controller, u16 buttons, s8 stick_x, s8 stick_y) {
    controller->rawStickX = stick_x;
    controller->rawStickY = stick_y;
    controller->buttonPressed = buttons & (buttons ^ controller->buttonDown);
    controller->buttonDown = buttons;
    adjust_analog_stick(controller);
}

void usb_comm_init(void) {
#ifdef TARGET_PS2
    if (sRemoteSema < 0) {
        ee_sema_t sema;
        memset(&sema, 0, sizeof(sema));
        sema.init_count = 1;
        sema.max_count = 1;
        sRemoteSema = CreateSema(&sema);
    }
#endif

    usb_comm_reset();
}

void usb_comm_reset(void) {
#ifdef TARGET_PS2
    if (sRemoteSema >= 0) {
        WaitSema(sRemoteSema);
    }
#endif
    memset(sRemoteStates, 0, sizeof(sRemoteStates));
#ifdef TARGET_PS2
    if (sRemoteSema >= 0) {
        SignalSema(sRemoteSema);
    }
#endif

    sParseIndex = 0;
}

static void usb_comm_store_packet(const Sm64UsbPacket *pkt) {
    u8 player_id = pkt->player_id;

    if (player_id >= SM64_USB_MAX_PLAYERS) {
        return;
    }

#ifdef TARGET_PS2
    if (sRemoteSema >= 0) {
        WaitSema(sRemoteSema);
    }
#endif

    sRemoteStates[player_id].valid = 1;
    sRemoteStates[player_id].buttons = pkt->buttons;
    sRemoteStates[player_id].stick_x = pkt->stick_x;
    sRemoteStates[player_id].stick_y = pkt->stick_y;
    sRemoteStates[player_id].x = pkt->x;
    sRemoteStates[player_id].y = pkt->y;
    sRemoteStates[player_id].z = pkt->z;

#ifdef TARGET_PS2
    if (sRemoteSema >= 0) {
        SignalSema(sRemoteSema);
    }
#endif
}

void usb_comm_consume_bytes(const u8 *data, u32 len) {
    u32 i;

    if (!data || len == 0) {
        return;
    }

    for (i = 0; i < len; i++) {
        u8 byte = data[i];

        if (sParseIndex == 0) {
            if (byte != SM64_USB_SYNC0) {
                continue;
            }
            sParseBuf[sParseIndex++] = byte;
            continue;
        }

        if (sParseIndex == 1) {
            if (byte != SM64_USB_SYNC1) {
                sParseIndex = 0;
                continue;
            }
            sParseBuf[sParseIndex++] = byte;
            continue;
        }

        sParseBuf[sParseIndex++] = byte;
        if (sParseIndex >= SM64_USB_PACKET_SIZE) {
            Sm64UsbPacket pkt;
            memcpy(&pkt, sParseBuf, sizeof(pkt));
            if (pkt.version == SM64_USB_VERSION) {
                usb_comm_store_packet(&pkt);
            }
            sParseIndex = 0;
        }
    }
}

void usb_comm_apply_remote_inputs(void) {
    u8 player_id;

#ifdef TARGET_PS2
    if (sRemoteSema >= 0) {
        WaitSema(sRemoteSema);
    }
#endif

    for (player_id = 0; player_id < SM64_USB_MAX_PLAYERS; player_id++) {
        u8 slot = (u8)(player_id + 1);

        if (!sRemoteStates[player_id].valid) {
            continue;
        }

        if (slot < ARRAY_COUNT(gControllers)) {
            usb_comm_update_controller(&gControllers[slot],
                                       sRemoteStates[player_id].buttons,
                                       sRemoteStates[player_id].stick_x,
                                       sRemoteStates[player_id].stick_y);
        }
    }

#ifdef TARGET_PS2
    if (sRemoteSema >= 0) {
        SignalSema(sRemoteSema);
    }
#endif
}
