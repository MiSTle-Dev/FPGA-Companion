#ifndef PS2HELPER_H
#define PS2HELPER_H

#include <stdbool.h>
#include <stdint.h>

// Append Set 2 bytes to an open HID keyboard SPI transaction.
// The code is a HID key usage or a modifier index from 0 to 7.
void ps2_send_scancode(uint8_t code, bool modifier, bool pressed);

#endif
