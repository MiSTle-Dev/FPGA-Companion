/* SPDX-License-Identifier: Apache-2.0 | Copyright 2026 Jens aus OWL */
/*
 * ps2kbd.h - PS/2 keyboard connected directly to the RP2040/RP2350
 *
 * Only built with ENABLE_PS2_KBD (cmake -DPS2_KBD=ON).
 *
 * Version 1.3.0
 *
 * Changelog:
 *   1.3.0  Version for the FPGA-Companion main line: feeds kbd_parse() with
 *          boot reports, lights follow the core (HID command 5), OSD key
 *          uses the configured menu hotkey
 *   1.0.0  First version (scancode set 2 -> HID, LED command 0xED,
 *          multimedia keys)
 */

#ifndef PS2KBD_H
#define PS2KBD_H

#define PS2KBD_VERSION "1.3.0"

#include <stdbool.h>
#include <stdint.h>

/* ---- Pins -------------------------------------------------------------- */
// CLK and DATA need a level shifter (e.g. BSS138) between the 5 V keyboard
// and the 3.3 V Pico. GP2/GP3 are taken by PIO-USB.
#ifndef PS2_CLK_PIN
#define PS2_CLK_PIN   10
#endif
#ifndef PS2_DATA_PIN
#define PS2_DATA_PIN  11
#endif

/* ---- Keyboard lights ---------------------------------------------------- */
// Num/Caps/Scroll follow the core (HID command 5) like USB keyboards.
// If the core sends no lights, Caps follows the Caps Lock key.

/* ---- Layout ------------------------------------------------------------ */
// 1 = ISO keyboard (key next to Enter -> HID 0x32), 0 = US (\ -> HID 0x31)
#ifndef PS2_ISO_LAYOUT
#define PS2_ISO_LAYOUT 1
#endif

/* ---- Extra keys (multimedia keys, see special_keys[] in ps2kbd.c) ------ */
// Disk keys 1-4 insert the image with "Disk N" in its name (from the same
// folder) into drive 0, for multi-disk games.

void ps2kbd_init(void);              // once, from mcu_hw_spi_init()
void ps2kbd_poll(void);              // periodically, from the USB task
bool ps2kbd_present(void);           // true once data has been received
void ps2kbd_core_leds(uint8_t leds); // lights wanted by the core (HID order:
                                     // bit 0 Num, 1 Caps, 2 Scroll)

#endif // PS2KBD_H
