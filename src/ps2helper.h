#ifndef PS2HELPER_H
#define PS2HELPER_H

#include <stdint.h>

// Append Set 2 bytes for the key event already sent over SPI.
void ps2_send_scancode(uint8_t event);

#endif
