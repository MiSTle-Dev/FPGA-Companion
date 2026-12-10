/* SPDX-License-Identifier: Apache-2.0 | Copyright 2026 Jens aus OWL */
/*
 * ps2kbd.c - PS/2 keyboard connected directly to the RP2040/RP2350
 *
 * Version 1.3.0 (changelog in ps2kbd.h)
 *
 * How it works:
 *  - GPIO IRQ on the falling CLK edge:
 *      receive: 11 bit frames (start, 8 data bits LSB first, odd parity, stop)
 *      send   : host-to-keyboard transfer (for the LED command 0xED)
 *  - received bytes go into a lock-free ring buffer (ISR -> task)
 *  - ps2kbd_poll() runs in the USB task:
 *      * decodes scancode set 2, keeps a key bitmap and feeds kbd_parse()
 *        with boot protocol reports, exactly like a USB keyboard
 *      * extra keys: reset, OSD, volume, disk swap
 *      * keyboard lights follow the core (HID command 5)
 *      * logs unmapped keys ("PS2: unmapped key: E0 xx")
 *
 * No PIO is used: on the Pico W PIO-USB and the CYW43 already use PIO.
 */

#include <string.h>
#include <strings.h>
#include <stdio.h>
#include <ctype.h>
#include "pico/stdlib.h"
#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "hardware/sync.h"

#include "FreeRTOS.h"
#include "task.h"

#include "ps2kbd.h"
#include "../hid.h"
#include "../debug.h"
#include "../menu.h"
#include "../sdc.h"
#include "../config.h"
#include "../sysctrl.h"
#include "../inifile.h"

// ------------------------------------------------------------------
// ring buffer ISR -> task (single producer, single consumer)
// ------------------------------------------------------------------
#define RB_SIZE 64                      // power of two
static volatile uint8_t rb_buf[RB_SIZE];
static volatile uint8_t rb_head = 0;    // written by the ISR only
static volatile uint8_t rb_tail = 0;    // written by the task only

// receive state of the ISR
static volatile uint16_t frame = 0;
static volatile uint8_t  bitcnt = 0;
static volatile uint32_t last_edge_us = 0;
static volatile uint32_t err_cnt = 0;
static volatile bool     seen = false;

// send state (host -> keyboard)
static volatile bool     tx_mode = false;
static volatile uint16_t tx_frame = 0;   // bits 0-7 data, 8 parity, 9 stop
static volatile uint8_t  tx_bit = 0;
static volatile int8_t   tx_result = 0;  // 0 busy/none, 1 ok, -1 error
static uint32_t          tx_t0 = 0;

// bits are ~100 us apart; a longer pause resynchronises the frame
#define PS2_BIT_TIMEOUT_US 500
#define PS2_TX_TIMEOUT_US  25000

// emulate open drain: 0 = drive low, 1 = release (pull-up)
static inline void line_set(uint pin, bool level) {
  if(level) gpio_set_dir(pin, GPIO_IN);
  else { gpio_put(pin, 0); gpio_set_dir(pin, GPIO_OUT); }
}

static void __not_in_flash_func(ps2_irq_handler)(void) {
  if(!(gpio_get_irq_event_mask(PS2_CLK_PIN) & GPIO_IRQ_EDGE_FALL))
    return;
  gpio_acknowledge_irq(PS2_CLK_PIN, GPIO_IRQ_EDGE_FALL);

  // ---- send: put the next bit on DATA at every falling edge ----
  if(tx_mode) {
    if(tx_bit < 10) {                    // 8 data bits, parity, stop
      line_set(PS2_DATA_PIN, (tx_frame >> tx_bit) & 1);
      tx_bit++;
    } else {                             // 11th clock: ACK from the keyboard
      tx_result = gpio_get(PS2_DATA_PIN) ? -1 : 1;
      line_set(PS2_DATA_PIN, 1);
      tx_mode = false;
      bitcnt = 0;
      frame = 0;
      last_edge_us = time_us_32();
    }
    return;
  }

  // ---- receive ----
  uint32_t now = time_us_32();
  if(bitcnt && (now - last_edge_us) > PS2_BIT_TIMEOUT_US) {
    bitcnt = 0;   // drop an incomplete frame
    frame = 0;
  }
  last_edge_us = now;

  // DATA is valid at the falling CLK edge
  if(gpio_get(PS2_DATA_PIN))
    frame |= (1u << bitcnt);
  bitcnt++;

  if(bitcnt < 11) return;

  uint16_t f = frame;
  bitcnt = 0;
  frame = 0;

  uint8_t data = (f >> 1) & 0xFF;
  bool start  = f & 0x001;
  bool parity = (f >> 9) & 1;
  bool stop   = (f >> 10) & 1;
  bool odd = (__builtin_popcount(data) + parity) & 1;

  if(start || !stop || !odd) {
    err_cnt++;
    return;
  }

  uint8_t next = (rb_head + 1) & (RB_SIZE - 1);
  if(next != rb_tail) {
    rb_buf[rb_head] = data;
    rb_head = next;
  }
  seen = true;
}

static bool rb_pop(uint8_t *b) {
  if(rb_tail == rb_head) return false;
  *b = rb_buf[rb_tail];
  rb_tail = (rb_tail + 1) & (RB_SIZE - 1);
  return true;
}

// start sending a byte to the keyboard (blocks for 120 us only)
static void ps2_tx_start(uint8_t b) {
  uint8_t p = (__builtin_popcount(b) & 1) ? 0 : 1;   // odd parity
  tx_frame = (uint16_t)b | ((uint16_t)p << 8) | (1u << 9);
  tx_bit = 0;
  tx_result = 0;

  gpio_set_irq_enabled(PS2_CLK_PIN, GPIO_IRQ_EDGE_FALL, false);
  line_set(PS2_CLK_PIN, 0);              // request to send: CLK low >= 100 us
  busy_wait_us_32(120);
  line_set(PS2_DATA_PIN, 0);             // start bit
  tx_mode = true;
  gpio_acknowledge_irq(PS2_CLK_PIN, GPIO_IRQ_EDGE_FALL);
  gpio_set_irq_enabled(PS2_CLK_PIN, GPIO_IRQ_EDGE_FALL, true);
  line_set(PS2_CLK_PIN, 1);              // release CLK, the keyboard clocks
  tx_t0 = time_us_32();
}

static void ps2_tx_abort(void) {
  tx_mode = false;
  line_set(PS2_DATA_PIN, 1);
  line_set(PS2_CLK_PIN, 1);
  bitcnt = 0;
  frame = 0;
  tx_result = -1;
}

// ------------------------------------------------------------------
// scancode set 2 -> HID usage
// 0xE0..0xE7 = HID modifiers (LCtrl, LShift, LAlt, LGUI, RCtrl, RShift, RAlt, RGUI)
// ------------------------------------------------------------------
static const uint8_t set2_to_hid[0x84] = {
  [0x01]=0x42, [0x03]=0x3E, [0x04]=0x3C, [0x05]=0x3A, [0x06]=0x3B, [0x07]=0x45,
  [0x09]=0x43, [0x0A]=0x41, [0x0B]=0x3F, [0x0C]=0x3D, [0x0D]=0x2B, [0x0E]=0x35,
  [0x11]=0xE2, [0x12]=0xE1, [0x14]=0xE0, [0x15]=0x14, [0x16]=0x1E,
  [0x1A]=0x1D, [0x1B]=0x16, [0x1C]=0x04, [0x1D]=0x1A, [0x1E]=0x1F,
  [0x21]=0x06, [0x22]=0x1B, [0x23]=0x07, [0x24]=0x08, [0x25]=0x21, [0x26]=0x20,
  [0x29]=0x2C, [0x2A]=0x19, [0x2B]=0x09, [0x2C]=0x17, [0x2D]=0x15, [0x2E]=0x22,
  [0x31]=0x11, [0x32]=0x05, [0x33]=0x0B, [0x34]=0x0A, [0x35]=0x1C, [0x36]=0x23,
  [0x3A]=0x10, [0x3B]=0x0D, [0x3C]=0x18, [0x3D]=0x24, [0x3E]=0x25,
  [0x41]=0x36, [0x42]=0x0E, [0x43]=0x0C, [0x44]=0x12, [0x45]=0x27, [0x46]=0x26,
  [0x49]=0x37, [0x4A]=0x38, [0x4B]=0x0F, [0x4C]=0x33, [0x4D]=0x13, [0x4E]=0x2D,
  [0x52]=0x34, [0x54]=0x2F, [0x55]=0x2E,
  [0x58]=0x39, [0x59]=0xE5, [0x5A]=0x28, [0x5B]=0x30,
#if PS2_ISO_LAYOUT
  [0x5D]=0x32,   // ISO: # ' (non-US #)
#else
  [0x5D]=0x31,   // US:  \ |
#endif
  [0x61]=0x64,   // ISO: < > |
  [0x66]=0x2A,
  [0x69]=0x59, [0x6B]=0x5C, [0x6C]=0x5F,
  [0x70]=0x62, [0x71]=0x63, [0x72]=0x5A, [0x73]=0x5D, [0x74]=0x5E, [0x75]=0x60,
  [0x76]=0x29, [0x77]=0x53, [0x78]=0x44, [0x79]=0x57, [0x7A]=0x5B, [0x7B]=0x56,
  [0x7C]=0x55, [0x7D]=0x61, [0x7E]=0x47,
  [0x83]=0x40,
};

static uint8_t set2_ext_to_hid(uint8_t sc) {
  switch(sc) {
    case 0x11: return 0xE6; // RAlt / AltGr
    case 0x14: return 0xE4; // RCtrl
    case 0x1F: return 0xE3; // LGUI
    case 0x27: return 0xE7; // RGUI
    case 0x2F: return 0x65; // Menu/Application
    case 0x4A: return 0x54; // KP /
    case 0x5A: return 0x58; // KP Enter
    case 0x69: return 0x4D; // End
    case 0x6B: return 0x50; // Left
    case 0x6C: return 0x4A; // Home
    case 0x70: return 0x49; // Insert
    case 0x71: return 0x4C; // Delete
    case 0x72: return 0x51; // Down
    case 0x74: return 0x4F; // Right
    case 0x75: return 0x52; // Up
    case 0x7A: return 0x4E; // Page Down
    case 0x7C: return 0x46; // Print Screen (E0 12 E0 7C, E0 12 is ignored)
    case 0x7D: return 0x4B; // Page Up
    default:   return 0x00; // incl. the "fake shifts" E0 12 / E0 59
  }
}

// ------------------------------------------------------------------
// Extra keys
// Common multimedia codes (Microsoft layout) plus some HP keys. Other
// keyboards may differ: unmapped keys show up in the log as
//   "PS2: unmapped key: E0 xx"
// and can be added here.
// ------------------------------------------------------------------
enum { SK_RESET = 1, SK_OSD, SK_VOL_UP, SK_VOL_DOWN, SK_MUTE, SK_DISK };

typedef struct {
  uint8_t ext;      // 1 = with E0 prefix
  uint8_t code;     // scancode set 2
  uint8_t action;
  uint8_t param;    // SK_DISK: disk number
  const char *name;
} special_key_t;

static const special_key_t special_keys[] = {
  { 1, 0x42, SK_RESET,    0, "HP round key" },
  { 1, 0x37, SK_RESET,    0, "Power"  },
  { 1, 0x3F, SK_RESET,    0, "Sleep"  },
  { 1, 0x5E, SK_RESET,    0, "Wake"   },
  { 1, 0x23, SK_MUTE,     0, "Mute"   },
  { 1, 0x21, SK_VOL_DOWN, 0, "Volume down" },
  { 1, 0x32, SK_VOL_UP,   0, "Volume up" },
  { 1, 0x3A, SK_OSD,      0, "WWW"    },
  { 1, 0x4B, SK_OSD,      0, "Menu"   },
  { 1, 0x33, SK_DISK,     1, "Disk 1" },
  { 1, 0x34, SK_DISK,     2, "Disk 2" },
  { 1, 0x3B, SK_DISK,     3, "Disk 3" },
  { 1, 0x2B, SK_DISK,     4, "Disk 4" },
};
#define SPECIAL_COUNT (sizeof(special_keys) / sizeof(special_keys[0]))

#define PS2_VOL_VAR  'A'   // volume variable of the core config
#define PS2_VOL_MAX  4     // NanoMig: 0 = mute .. 4 = 100%

// ------------------------------------------------------------------
// keyboard state
// ------------------------------------------------------------------
static struct hid_kbd_state_S kbd_state;
static uint8_t keys[32];                 // bitmap of pressed HID usages
static uint8_t modifiers = 0;

static bool    pfx_e0 = false;
static bool    pfx_f0 = false;
static uint8_t skip   = 0;     // remaining bytes of the pause sequence
static uint32_t sk_down = 0;   // pressed extra keys (one bit per table entry)
static uint16_t unknown_last = 0xFFFF;
static bool    caps_on = false;  // local Caps Lock state (if the core sends no lights)
static bool    kbd_ready = false;

// lights
enum { LS_IDLE, LS_WAIT_ACK_CMD, LS_WAIT_ACK_VAL };
static uint8_t  led_state = LS_IDLE;
static uint8_t  led_sent = 0xFF;      // 0xFF = unknown -> send again
static uint8_t  led_pending = 0;
static uint32_t led_deadline = 0;
static uint32_t led_last = 0;
static uint8_t  led_fail = 0;
static bool     got_ack = false, got_resend = false;
static volatile uint8_t core_leds = 0;       // HID order: 0 Num, 1 Caps, 2 Scroll
static volatile bool    core_leds_valid = false;

// PS/2 light bits: 0 = Scroll, 1 = Num, 2 = Caps
#define PS2_LEDBIT_SCROLL 0x01
#define PS2_LEDBIT_NUM    0x02
#define PS2_LEDBIT_CAPS   0x04

static inline uint32_t now_ms(void) { return to_ms_since_boot(get_absolute_time()); }

// send the current key state as a boot protocol report (max. 6 keys)
static void push_state(void) {
  uint8_t report[8] = { modifiers, 0, 0, 0, 0, 0, 0, 0 };
  int n = 2;
  for(int hid = 4; hid < 256 && n < 8; hid++)
    if(keys[hid >> 3] & (1u << (hid & 7)))
      report[n++] = (uint8_t)hid;
  kbd_parse(NULL, &kbd_state, report, 8);
}

static void set_key(uint8_t hid, bool pressed) {
  if(!hid) return;

  if(hid >= 0xE0 && hid <= 0xE7) {
    uint8_t bit = 1u << (hid - 0xE0);
    uint8_t m = pressed ? (modifiers | bit) : (modifiers & ~bit);
    if(m == modifiers) return;           // ignore typematic repeat
    modifiers = m;
  } else {
    uint8_t mask = 1u << (hid & 7);
    bool was = keys[hid >> 3] & mask;
    if(was == pressed) return;           // ignore typematic repeat
    if(pressed) keys[hid >> 3] |= mask;
    else        keys[hid >> 3] &= ~mask;
    if(hid == 0x39 && pressed) caps_on = !caps_on;
  }
  push_state();
}

/* ---- extra key actions --------------------------------------------------- */
static int volume_get(void) {
  for(menu_variable_t *v = menu_get_variables(); v; v = v->next)
    if(v->id == PS2_VOL_VAR) return v->value;
  return -1;
}

static void volume_change(int action) {
  static int8_t before_mute = 2;
  int v = volume_get();
  if(v < 0) { debugf("PS2: core has no volume setting"); return; }
  if(action == SK_VOL_UP   && v < PS2_VOL_MAX) v++;
  if(action == SK_VOL_DOWN && v > 0)           v--;
  if(action == SK_MUTE) {
    if(v > 0) { before_mute = (int8_t)v; v = 0; }
    else      v = before_mute;
  }
  menu_set_value(PS2_VOL_VAR, (int8_t)v);
  debugf("PS2: volume %d", v);
}

static void core_reset(void) {
  config_action_t *a = config_get_action("reset");
  if(a) sys_run_action(a);
  else {
    sys_set_val('R', 1);
    vTaskDelay(pdMS_TO_TICKS(20));
    sys_set_val('R', 0);
  }
  debugf("PS2: reset");
}

// tap the configured OSD hotkey (default F12)
static void osd_key(void) {
  int hotkey = inifile_config_get_int("menu", "hotkey", 0x45);
  if(!hotkey) hotkey = 0x45;
  set_key((uint8_t)hotkey, true);
  set_key((uint8_t)hotkey, false);
}

// replace "Disk N" (also "Disk_N", "DiskN", "Disk-N") in the name of the
// image in DF0 by the requested number and insert that image
static void disk_swap(int n) {
  char *cur = sdc_get_image_name(0);
  if(!cur) { debugf("PS2: DF0 is empty"); return; }

  char name[256];
  snprintf(name, sizeof(name), "%s", cur);
  char *p = NULL;
  for(char *s = name; *s; s++)
    if(!strncasecmp(s, "disk", 4)) p = s + 4;     // last occurrence
  if(!p) { debugf("PS2: no 'Disk N' in name %s", cur); return; }
  while(*p == ' ' || *p == '_' || *p == '-') p++;
  if(!isdigit((unsigned char)*p)) { debugf("PS2: no 'Disk N' in name %s", cur); return; }
  char *q = p;
  while(isdigit((unsigned char)*q)) q++;

  char newname[256];
  snprintf(newname, sizeof(newname), "%.*s%d%s", (int)(p - name), name, n, q);
  if(!strcmp(newname, cur)) return;

  char full[320];
  char *cwd = sdc_get_cwd(0);
  snprintf(full, sizeof(full), "%s/%s", cwd ? cwd : CARD_MOUNTPOINT, newname);
  FILINFO fno;
  sdc_lock();
  FRESULT r = f_stat(full, &fno);
  sdc_unlock();
  if(r != FR_OK) { debugf("PS2: %s not found", newname); return; }

  if(sdc_image_open(0, newname) == 0) debugf("PS2: DF0 <- %s", newname);
  else                                 debugf("PS2: inserting %s failed", newname);
}

static void special_do(const special_key_t *k) {
  debugf("PS2: extra key %s", k->name);
  switch(k->action) {
    case SK_RESET:    core_reset(); break;
    case SK_OSD:      osd_key(); break;
    case SK_VOL_UP:
    case SK_VOL_DOWN:
    case SK_MUTE:     volume_change(k->action); break;
    case SK_DISK:     disk_swap(k->param); break;
  }
}

static int special_find(bool ext, uint8_t code) {
  for(unsigned i = 0; i < SPECIAL_COUNT; i++)
    if(special_keys[i].ext == ext && special_keys[i].code == code) return (int)i;
  return -1;
}

/* ---- byte decoding ------------------------------------------------------- */
static void handle_byte(uint8_t b) {
  if(skip) { skip--; return; }

  switch(b) {
    case 0xAA:                 // BAT ok (keyboard powered up / reset)
      debugf("PS2: keyboard detected (BAT 0xAA)");
      kbd_release_all(&kbd_state);
      memset(&kbd_state, 0, sizeof(kbd_state));
      memset(keys, 0, sizeof(keys));
      modifiers = 0;
      pfx_e0 = pfx_f0 = false;
      kbd_ready = true;
      led_sent = 0xFF;         // set the lights again
      led_fail = 0;
      led_state = LS_IDLE;
      return;
    case 0xFA: got_ack = true;    pfx_e0 = pfx_f0 = false; return;   // ACK
    case 0xFE: got_resend = true; pfx_e0 = pfx_f0 = false; return;   // resend
    case 0x00: case 0xFF:      // buffer overrun / error
    case 0xEE: case 0xFC:      // echo / BAT error
      pfx_e0 = pfx_f0 = false;
      return;
    case 0xE0: pfx_e0 = true; return;
    case 0xF0: pfx_f0 = true; return;
    case 0xE1:                 // Pause: E1 14 77 E1 F0 14 F0 77 (no break code)
      skip = 7;
      set_key(0x48, true);
      set_key(0x48, false);
      pfx_e0 = pfx_f0 = false;
      return;
  }

  bool ext = pfx_e0, brk = pfx_f0;
  pfx_e0 = pfx_f0 = false;
  kbd_ready = true;

  // extra keys first
  int sk = special_find(ext, b);
  if(sk >= 0) {
    uint32_t bit = 1u << sk;
    if(!brk && !(sk_down & bit)) { sk_down |= bit; special_do(&special_keys[sk]); }
    if(brk) sk_down &= ~bit;
    return;
  }

  uint8_t hid = ext ? set2_ext_to_hid(b) : (b < sizeof(set2_to_hid) ? set2_to_hid[b] : 0);
  if(!hid) {
    bool fake_shift = ext && (b == 0x12 || b == 0x59);
    uint16_t id = (uint16_t)(ext ? 0xE000 : 0) | b;
    if(!fake_shift && !brk && unknown_last != id) {
      debugf("PS2: unmapped key: %s%02X", ext ? "E0 " : "", b);
      unknown_last = id;
    }
    if(brk && unknown_last == id) unknown_last = 0xFFFF;
    return;
  }
  set_key(hid, !brk);
}

/* ---- lights -------------------------------------------------------------- */
static void led_fail_step(uint32_t now, const char *why) {
  led_state = LS_IDLE;
  led_last = now;
  led_fail++;
  debugf("PS2: LED command failed (%s), attempt %u", why, led_fail);
}

static const char *fail_reason(void) {
  if(got_resend)    return "keyboard requested resend";
  if(tx_result < 0) return "transfer failed, no ACK bit";
  return "no 0xFA reply";
}

// wanted state of the three lights, in PS/2 bit order
static uint8_t leds_wanted(uint32_t now) {
  uint8_t want = 0;
  uint8_t cl = core_leds;
  bool caps = core_leds_valid ? (cl & 0x02) : caps_on;
  if(caps) want |= PS2_LEDBIT_CAPS;

  (void)now;
  if(cl & 0x01) want |= PS2_LEDBIT_NUM;
  if(cl & 0x04) want |= PS2_LEDBIT_SCROLL;
  return want;
}

static void led_poll(void) {
  uint32_t now = now_ms();

  if(tx_mode && (time_us_32() - tx_t0) > PS2_TX_TIMEOUT_US) {
    ps2_tx_abort();
    debugf("PS2: transfer aborted (timeout)");
  }

  uint8_t want = leds_wanted(now);

  switch(led_state) {
    case LS_IDLE:
      // after 5 failures retry only every 2 s
      if(kbd_ready && !tx_mode && want != led_sent &&
         (now - led_last) >= (led_fail >= 5 ? 2000u : 30u)) {
        led_pending = want;
        got_ack = got_resend = false;
        ps2_tx_start(0xED);
        led_state = LS_WAIT_ACK_CMD;
        led_deadline = now + 40;
      }
      break;

    case LS_WAIT_ACK_CMD:
      if(got_ack && !tx_mode) {
        got_ack = false;
        ps2_tx_start(led_pending);
        led_state = LS_WAIT_ACK_VAL;
        led_deadline = now + 40;
      } else if(got_resend || tx_result < 0 || (int32_t)(now - led_deadline) > 0) {
        led_fail_step(now, fail_reason());
      }
      break;

    case LS_WAIT_ACK_VAL:
      if(got_ack) {
        got_ack = false;
        if(led_fail || led_sent == 0xFF)
          debugf("PS2: lights set (0x%02X)", led_pending);
        led_sent = led_pending;
        led_state = LS_IDLE;
        led_last = now;
        led_fail = 0;
      } else if(got_resend || tx_result < 0 || (int32_t)(now - led_deadline) > 0) {
        led_fail_step(now, fail_reason());
      }
      break;
  }
}

// ------------------------------------------------------------------
// public functions
// ------------------------------------------------------------------
void ps2kbd_init(void) {
  debugf("PS2: v%s CLK=GP%d DATA=GP%d", PS2KBD_VERSION, PS2_CLK_PIN, PS2_DATA_PIN);

  memset(&kbd_state, 0, sizeof(kbd_state));
  memset(keys, 0, sizeof(keys));

  // CLK/DATA: open drain, the level shifter module has the pull-ups
  gpio_init(PS2_CLK_PIN);
  gpio_set_dir(PS2_CLK_PIN, GPIO_IN);
  gpio_pull_up(PS2_CLK_PIN);
  gpio_init(PS2_DATA_PIN);
  gpio_set_dir(PS2_DATA_PIN, GPIO_IN);
  gpio_pull_up(PS2_DATA_PIN);


  gpio_add_raw_irq_handler(PS2_CLK_PIN, ps2_irq_handler);
  gpio_set_irq_enabled(PS2_CLK_PIN, GPIO_IRQ_EDGE_FALL, true);
  irq_set_enabled(IO_IRQ_BANK0, true);
}

void ps2kbd_poll(void) {
  uint8_t b;
  while(rb_pop(&b))
    handle_byte(b);

  led_poll();

  static uint32_t last_err = 0;
  if(err_cnt != last_err) {
    debugf("PS2: frame errors total: %lu", (unsigned long)err_cnt);
    last_err = err_cnt;
  }
}

bool ps2kbd_present(void) {
  return seen;
}

void ps2kbd_core_leds(uint8_t leds) {
  core_leds = leds & 0x07;
  core_leds_valid = true;
}
