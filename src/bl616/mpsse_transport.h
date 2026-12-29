#ifndef BL616_TRANSPORT_H
#define BL616_TRANSPORT_H

#include <stdint.h>

void bl616_jtag_receive(const uint8_t *packet, uint32_t length);
void bl616_jtag_rearm(void);

#endif
