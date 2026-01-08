/*
# _____     ___ ____     ___ ____
#  ____|   |    ____|   |        | |____|
# |     ___|   |____ ___|    ____| |    \    PS2DEV Open Source Project.
#-----------------------------------------------------------------------
# Copyright 2001-2004, ps2dev - http://www.ps2dev.org
# Licenced under Academic Free License version 2.0
# Review ps2sdk README & LICENSE files for further details.
*/

/**
 * @file
 * USB CDC-ACM bridge driver for PS2 (RPC skeleton matches ps2mouse).
 */

#include "types.h"
#include "loadcore.h"
#include "sifcmd.h"
#include "sifrpc.h"
#include "stdio.h"
#include "sysclib.h"
#include "thbase.h"
#include "thsemap.h"
#include "usbd.h"
#include "usbd_macro.h"

#include "sm64_usb_rpc.h"

#define MODNAME "SM64_USB"
IRX_ID(MODNAME, 1, 0);

#define CDC_RPC_ID SM64_USB_RPC_ID

#define CDC_CMD_STATUS SM64_USB_CMD_STATUS
#define CDC_CMD_READ   SM64_USB_CMD_READ
#define CDC_CMD_WRITE  SM64_USB_CMD_WRITE

#define CDC_RPC_MAX_DATA SM64_USB_RPC_MAX_DATA

#define CDC_SUBCLASS_ACM 0x02
#define CDC_PROTOCOL_AT  0x01
#define CDC_PROTOCOL_NONE 0x00

#define CDC_REQ_SET_LINE_CODING        0x20
#define CDC_REQ_SET_CONTROL_LINE_STATE 0x22

#define CDC_LINE_STATE_DTR 0x0001
#define CDC_LINE_STATE_RTS 0x0002

typedef Sm64UsbRpcPacket CdcRpcPacket;

typedef Sm64UsbStatus CdcStatus;

typedef struct {
    int sema;
    int result;
    int size;
} UsbCallbackData;

typedef struct __attribute__((packed)) {
    u32 dwDTERate;
    u8 bCharFormat;
    u8 bParityType;
    u8 bDataBits;
} CdcLineCoding;

static SifRpcDataQueue_t cdc_queue __attribute__((aligned(16)));
static SifRpcServerData_t cdc_server __attribute__((aligned(16)));
static int cdc_rpc_buffer[512] __attribute__((aligned(4)));

static sceUsbdLddOps cdc_driver = { NULL, NULL, "SM64_USB", NULL, NULL, NULL, 0, 0, 0, 0, 0, NULL };

static int sDevId = -1;
static int sCandidateDevId = -1;
static int sControlPipe = -1;
static int sBulkInPipe = -1;
static int sBulkOutPipe = -1;
static int sReady = 0;
static int sClaimed = 0;
static int sControlInterface = -1;
static int sDataInterface = -1;
static UsbEndpointDescriptor sBulkInDesc;
static UsbEndpointDescriptor sBulkOutDesc;
static int sXferSema = -1;
static int sReadSema = -1;
static int sRingSema = -1;
static int sLastRead = 0;
static int sLastWrite = 0;
static int sLastError = 0;

static u8 sReadBuf[CDC_RPC_MAX_DATA] __attribute__((aligned(16)));
static u8 sWriteBuf[CDC_RPC_MAX_DATA] __attribute__((aligned(16)));
static u8 sReadThreadBuf[CDC_RPC_MAX_DATA] __attribute__((aligned(16)));

#define CDC_RING_SIZE 1024
static u8 sRingBuf[CDC_RING_SIZE];
static int sRingHead = 0;
static int sRingTail = 0;

static int ring_count(void) {
    if (sRingHead >= sRingTail) {
        return sRingHead - sRingTail;
    }
    return CDC_RING_SIZE - sRingTail + sRingHead;
}

static void ring_push(const u8 *data, int len) {
    int i;

    if (len <= 0) {
        return;
    }

    WaitSema(sRingSema);
    for (i = 0; i < len; i++) {
        int next = (sRingHead + 1) % CDC_RING_SIZE;
        if (next == sRingTail) {
            sRingTail = (sRingTail + 1) % CDC_RING_SIZE;
        }
        sRingBuf[sRingHead] = data[i];
        sRingHead = next;
    }
    SignalSema(sRingSema);
}

static int ring_pop(u8 *out, int len) {
    int i;
    int count;

    if (len <= 0) {
        return 0;
    }

    WaitSema(sRingSema);
    count = ring_count();
    if (len > count) {
        len = count;
    }
    for (i = 0; i < len; i++) {
        out[i] = sRingBuf[sRingTail];
        sRingTail = (sRingTail + 1) % CDC_RING_SIZE;
    }
    SignalSema(sRingSema);
    return len;
}

static void usb_callback(int resultCode, int bytes, void *arg) {
    UsbCallbackData *data = (UsbCallbackData *)arg;
    data->result = resultCode;
    data->size = bytes;
    SignalSema(data->sema);
}

static int usb_control_transfer(int request_type, int request, int value, int index, void *data, int length, int sema) {
    UsbCallbackData cb;
    cb.sema = sema;
    cb.result = USB_RC_UNKNOWN;
    cb.size = 0;

    if (sceUsbdControlTransfer(sControlPipe, request_type, request, value, index, length, data, usb_callback, &cb) != USB_RC_OK) {
        return USB_RC_UNKNOWN;
    }

    WaitSema(cb.sema);
    return cb.result;
}

static int usb_bulk_transfer(int pipe, u8 *buf, int len, int sema) {
    UsbCallbackData cb;
    cb.sema = sema;
    cb.result = USB_RC_UNKNOWN;
    cb.size = 0;

    if (sceUsbdBulkTransfer(pipe, buf, len, usb_callback, &cb) != USB_RC_OK) {
        return USB_RC_UNKNOWN;
    }

    WaitSema(cb.sema);
    if (cb.result != USB_RC_OK) {
        return cb.result;
    }

    return cb.size;
}

static int usb_set_configuration(int configEndp, int configNumber) {
    UsbCallbackData cb;
    cb.sema = sXferSema;
    cb.result = USB_RC_UNKNOWN;
    cb.size = 0;

    if (sceUsbdSetConfiguration(configEndp, configNumber, usb_callback, &cb) != USB_RC_OK) {
        return USB_RC_UNKNOWN;
    }

    WaitSema(cb.sema);
    return cb.result;
}

static int usb_set_interface(int configEndp, int interface, int altSetting) {
    UsbCallbackData cb;
    cb.sema = sXferSema;
    cb.result = USB_RC_UNKNOWN;
    cb.size = 0;

    if (sceUsbdSetInterface(configEndp, interface, altSetting, usb_callback, &cb) != USB_RC_OK) {
        return USB_RC_UNKNOWN;
    }

    WaitSema(cb.sema);
    return cb.result;
}

static int cdc_parse_config(UsbConfigDescriptor *conf) {
    u8 *ptr = (u8 *)conf + conf->bLength;
    u8 *end = (u8 *)conf + conf->wTotalLength;
    int current_class = -1;
    int current_subclass = -1;
    int current_proto = -1;
    int current_if = -1;
    int bulk_in_found = 0;
    int bulk_out_found = 0;

    sControlInterface = -1;
    sDataInterface = -1;
    memset(&sBulkInDesc, 0, sizeof(sBulkInDesc));
    memset(&sBulkOutDesc, 0, sizeof(sBulkOutDesc));

    while (ptr + 2 <= end) {
        u8 len = ptr[0];
        u8 type = ptr[1];

        if (len < 2 || ptr + len > end) {
            break;
        }

        if (type == USB_DT_INTERFACE) {
            UsbInterfaceDescriptor *intf = (UsbInterfaceDescriptor *)ptr;
            current_if = intf->bInterfaceNumber;
            current_class = intf->bInterfaceClass;
            current_subclass = intf->bInterfaceSubClass;
            current_proto = intf->bInterfaceProtocol;

            if (current_class == USB_CLASS_COMM && current_subclass == CDC_SUBCLASS_ACM &&
                (current_proto == CDC_PROTOCOL_AT || current_proto == CDC_PROTOCOL_NONE)) {
                sControlInterface = current_if;
            } else if (current_class == USB_CLASS_DATA) {
                sDataInterface = current_if;
                bulk_in_found = 0;
                bulk_out_found = 0;
            }
        } else if (type == USB_DT_ENDPOINT) {
            if (current_class == USB_CLASS_DATA && current_if == sDataInterface) {
                UsbEndpointDescriptor *endp = (UsbEndpointDescriptor *)ptr;
                if ((endp->bmAttributes & USB_ENDPOINT_XFERTYPE_MASK) == USB_ENDPOINT_XFER_BULK) {
                    if ((endp->bEndpointAddress & USB_ENDPOINT_DIR_MASK) == USB_DIR_IN) {
                        memcpy(&sBulkInDesc, endp, sizeof(sBulkInDesc));
                        bulk_in_found = 1;
                    } else {
                        memcpy(&sBulkOutDesc, endp, sizeof(sBulkOutDesc));
                        bulk_out_found = 1;
                    }
                }
            }
        }

        if (sDataInterface >= 0 && bulk_in_found && bulk_out_found) {
            return 1;
        }

        ptr += len;
    }

    return 0;
}

static int cdc_set_line_coding(void) {
    CdcLineCoding line;

    line.dwDTERate = 153600;
    line.bCharFormat = 0;
    line.bParityType = 0;
    line.bDataBits = 8;

    return usb_control_transfer(
        USB_DIR_OUT | USB_TYPE_CLASS | USB_RECIP_INTERFACE,
        CDC_REQ_SET_LINE_CODING,
        0,
        sControlInterface,
        &line,
        sizeof(line),
        sXferSema);
}

static int cdc_set_control_line_state(int state) {
    return usb_control_transfer(
        USB_DIR_OUT | USB_TYPE_CLASS | USB_RECIP_INTERFACE,
        CDC_REQ_SET_CONTROL_LINE_STATE,
        state,
        sControlInterface,
        NULL,
        0,
        sXferSema);
}

static int cdc_probe(int devId) {
    UsbDeviceDescriptor *dev;
    UsbConfigDescriptor *conf;

    if (sDevId >= 0 || sCandidateDevId >= 0) {
        return 0;
    }

    dev = (UsbDeviceDescriptor *)sceUsbdScanStaticDescriptor(devId, NULL, USB_DT_DEVICE);
    if (!dev) {
        return 0;
    }

    if (dev->bNumConfigurations < 1) {
        return 0;
    }

    conf = (UsbConfigDescriptor *)sceUsbdScanStaticDescriptor(devId, dev, USB_DT_CONFIG);
    if (!conf || conf->bNumInterfaces < 1) {
        return 0;
    }

    if (!cdc_parse_config(conf)) {
        return 0;
    }

    sCandidateDevId = devId;
    return 1;
}

static int cdc_connect(int devId) {
    UsbDeviceDescriptor *dev;
    UsbConfigDescriptor *conf;
    int ret;

    if (sCandidateDevId >= 0 && devId != sCandidateDevId) {
        return 0;
    }

    dev = (UsbDeviceDescriptor *)sceUsbdScanStaticDescriptor(devId, NULL, USB_DT_DEVICE);
    if (!dev) {
        return 0;
    }

    conf = (UsbConfigDescriptor *)sceUsbdScanStaticDescriptor(devId, dev, USB_DT_CONFIG);
    if (!conf) {
        return 0;
    }

    sControlPipe = sceUsbdOpenPipe(devId, NULL);
    if (sControlPipe < 0) {
        return 0;
    }

    ret = usb_set_configuration(sControlPipe, conf->bConfigurationValue);
    if (ret != USB_RC_OK) {
        sLastError = ret;
        return 0;
    }

    ret = usb_set_interface(sControlPipe, sDataInterface, 0);
    if (ret != USB_RC_OK) {
        sLastError = ret;
        return 0;
    }

    if (sControlInterface >= 0 && sControlInterface != sDataInterface) {
        ret = usb_set_interface(sControlPipe, sControlInterface, 0);
        if (ret != USB_RC_OK) {
            sLastError = ret;
            return 0;
        }
    }

    sBulkOutPipe = sceUsbdOpenPipeAligned(devId, &sBulkOutDesc);
    sBulkInPipe = sceUsbdOpenPipeAligned(devId, &sBulkInDesc);

    if (sBulkInPipe < 0 || sBulkOutPipe < 0) {
        return 0;
    }

    if (sControlInterface < 0) {
        sControlInterface = sDataInterface;
    }

    ret = cdc_set_line_coding();
    if (ret != USB_RC_OK) {
        sLastError = ret;
    }

    ret = cdc_set_control_line_state(CDC_LINE_STATE_DTR | CDC_LINE_STATE_RTS);
    if (ret != USB_RC_OK) {
        sLastError = ret;
    }

    sDevId = devId;
    sCandidateDevId = -1;
    sReady = 1;
    sClaimed = 1;
    sLastRead = 0;
    sLastWrite = 0;

    return 1;
}

static int cdc_disconnect(int devId) {
    if (devId == sDevId) {
        sReady = 0;
        sClaimed = 0;
        if (sBulkInPipe >= 0) {
            sceUsbdClosePipe(sBulkInPipe);
            sBulkInPipe = -1;
        }
        if (sBulkOutPipe >= 0) {
            sceUsbdClosePipe(sBulkOutPipe);
            sBulkOutPipe = -1;
        }
        if (sControlPipe >= 0) {
            sceUsbdClosePipe(sControlPipe);
            sControlPipe = -1;
        }
        sDevId = -1;
    }

    if (devId == sCandidateDevId) {
        sCandidateDevId = -1;
    }

    return 1;
}

static int cdc_init(void) {
    iop_sema_t sema;

    sema.attr = SA_THFIFO;
    sema.initial = 0;
    sema.max = 1;
    sXferSema = CreateSema(&sema);
    sReadSema = CreateSema(&sema);

    sema.attr = SA_THFIFO;
    sema.initial = 1;
    sema.max = 1;
    sRingSema = CreateSema(&sema);

    cdc_driver.probe = cdc_probe;
    cdc_driver.connect = cdc_connect;
    cdc_driver.disconnect = cdc_disconnect;

    if (sceUsbdRegisterLdd(&cdc_driver) < 0) {
        printf("ERROR: Couldn't register CDC driver\n");
        return 1;
    }

    return 0;
}

static void readThread(void *param) {
    (void)param;

    while (1) {
        int ret;

        if (!sReady || sBulkInPipe < 0) {
            DelayThread(10000);
            continue;
        }

        ret = usb_bulk_transfer(sBulkInPipe, sReadThreadBuf, CDC_RPC_MAX_DATA, sReadSema);
        if (ret > 0) {
            ring_push(sReadThreadBuf, ret);
            sLastRead = ret;
        } else if (ret < 0) {
            sLastError = ret;
            DelayThread(10000);
        } else {
            DelayThread(1000);
        }
    }
}

static void cdc_fill_status(CdcRpcPacket *out) {
    CdcStatus status;

    memset(&status, 0, sizeof(status));
    status.ready = (u8)(sReady ? 1 : 0);
    status.claimed = (u8)(sClaimed ? 1 : 0);
    status.last_error = (u8)(sLastError & 0xFF);
    status.last_read = (u16)sLastRead;
    status.last_write = (u16)sLastWrite;
    status.dev_id = (u16)(sDevId >= 0 ? sDevId : 0);

    out->len = sizeof(status);
    memcpy(out->data, &status, sizeof(status));
}

static void *rpcCommandHandler(u32 command, void *buffer, int size) {
    CdcRpcPacket *pkt = (CdcRpcPacket *)buffer;
    CdcRpcPacket *out = (CdcRpcPacket *)cdc_rpc_buffer;
    int len;
    int ret;

    (void)size;

    switch (command) {
        case CDC_CMD_STATUS:
            cdc_fill_status(out);
            break;
        case CDC_CMD_READ:
            len = (int)pkt->len;
            if (len <= 0) {
                out->len = 0;
                break;
            }
            if (len > CDC_RPC_MAX_DATA) {
                len = CDC_RPC_MAX_DATA;
            }
            ret = ring_pop(sReadBuf, len);
            if (ret > 0) {
                out->len = (u32)ret;
                memcpy(out->data, sReadBuf, ret);
            } else {
                out->len = 0;
            }
            break;
        case CDC_CMD_WRITE:
            if (!sReady || sBulkOutPipe < 0) {
                out->len = 0;
                break;
            }
            len = (int)pkt->len;
            if (len <= 0) {
                out->len = 0;
                break;
            }
            if (len > CDC_RPC_MAX_DATA) {
                len = CDC_RPC_MAX_DATA;
            }
            memcpy(sWriteBuf, pkt->data, len);
            ret = usb_bulk_transfer(sBulkOutPipe, sWriteBuf, len, sXferSema);
            if (ret < 0) {
                sLastError = ret;
                out->len = 0;
            } else {
                out->len = (u32)ret;
                sLastWrite = ret;
            }
            break;
        default:
            out->len = 0;
            break;
    }

    return out;
}

static void rpcMainThread(void *param) {
    int tid;

    (void)param;

    sceSifInitRpc(0);
    printf("SM64_USB - USB CDC Library\n");

    tid = GetThreadId();
    sceSifSetRpcQueue(&cdc_queue, tid);
    sceSifRegisterRpc(&cdc_server, CDC_RPC_ID, (void *)rpcCommandHandler, (u8 *)&cdc_rpc_buffer, 0, 0, &cdc_queue);
    sceSifRpcLoop(&cdc_queue);
}

int _start(int argc, char *argv[]) {
    iop_thread_t param;
    int th;
    int rd;

    (void)argc;
    (void)argv;

    cdc_init();

    param.attr = TH_C;
    param.thread = rpcMainThread;
    param.priority = 40;
    param.stacksize = 0x800;
    param.option = 0;

    th = CreateThread(&param);
    param.thread = readThread;
    rd = CreateThread(&param);
    if (th > 0) {
        StartThread(th, NULL);
    }
    if (rd > 0) {
        StartThread(rd, NULL);
    }

    if (th > 0 && rd > 0) {
        return MODULE_RESIDENT_END;
    }

    return MODULE_NO_RESIDENT_END;
}
