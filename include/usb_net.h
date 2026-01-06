#ifndef USB_NET_H
#define USB_NET_H

#include <PR/ultratypes.h>

extern f32 read_usb_posX;
extern f32 read_usb_posY;
extern f32 read_usb_posZ;

void usb_update(void);
void incoming_usb_pos(f32 *x, f32 *y, f32 *z);

#endif // USB_NET_H
