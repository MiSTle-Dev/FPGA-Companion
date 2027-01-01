/*
  mcu_hw.c - bl616 hardware driver
*/

#include <FreeRTOS.h>
#include "board_flash_psram.h"
#include "mm.h"
#if defined(CONFIG_PSRAM) || defined(CONFIG_PSRAM_XIP)
#include "psram_heap_init.h"
#endif
#include "semphr.h"
#include "async_event.h"

#include "usbh_core.h"
#include "usbh_hid.h"
#include "usbh_hub.h"
#include "usbh_xbox.h"
#include "usbh_msc.h"
#include "usb_def.h"
#include "bflb_name.h"
#include "bflb_build_info.h"
#include "sysinit.h"
#include "bflb_efuse.h"
#include "bflb_sf_ctrl.h"
#include "../usb_controller_maps.h"
#include "ff.h"
#include "fatfs_diskio_register.h"

#include "../spi.h"
#include "../hid.h"
#include "../sdc.h"
#include "../sysctrl.h"
#include "../debug.h"
#include "../mcu_hw.h"
#include "../inifile.h"
#include "../menu.h"
#include "../gowin.h"

#include <bl616_hbn.h>
#include "bl616_glb.h"
#include "bflb_mtimer.h"
#include "bflb_spi.h"
#include "bflb_gpio.h"
#include "bflb_wdg.h"
#include "bflb_sdh.h"
#ifdef CONFIG_CONSOLE_WO
#include "bflb_wo.h"
#else
#include "shell.h"
#include "bflb_uart.h"
#endif
#include "bflb_clock.h"
#include "bflb_flash.h"
#include "bflb_sec_mutex.h"

#include "lwip/opt.h"
#include "lwip/init.h"
#include "netif/etharp.h"
#include "lwip/netif.h"
#include "lwip/netifapi.h"
#include "lwip/dhcp.h"
#include "lwip/prot/dhcp.h"
#include "lwip/apps/sntp.h"
#include "usbh_rtl8152.h"
#include "usbh_asix.h"

#include <lwip/tcpip.h>
#include <lwip/sockets.h>
#include <lwip/netdb.h>
#include <lwip/pbuf.h>
#include <lwip/tcp.h>
#include <lwip/dns.h>
#ifdef CONFIG_WIFI6
#include "wifi_mgmr_ext.h"
#include "rfparam_adapter.h"
#endif

#include "bflb_rtc.h" 
#include "board.h"
#include "task.h"
#include "timers.h"
#include "bflb_irq.h"
#include "../at_wifi.h"
#include <time.h>

//#define DEBUG_JTAG
//#define DEBUG_TAP

#ifdef TANG_CONSOLE60K
#warning "Building for TANG_CONSOLE60K internal BL616"
#define BOARD_NAME "Console60k"
#include "../jtag.h"
#include "./sdc_direct.h"
#define PIN_JTAGSEL  GPIO_PIN_28
#define PIN_UART_TX  GPIO_PIN_30
#define PIN_UART_RX  GPIO_PIN_22
#elif TANG_NANO20K
#warning "Building for TANG_NANO20K internal BL616"
#define BOARD_NAME "Nano20k"
#include "../jtag.h"
#include "./sdc_direct.h"
#define PIN_UART_TX  GPIO_PIN_11
#define PIN_UART_RX  GPIO_PIN_20
#elif TANG_NANO20K_V3923
#warning "Building for TANG_NANO20K internal BL616 v3923"
#define BOARD_NAME "Nano20k v3923"
#include "../jtag.h"
#include "./sdc_direct.h"
#define PIN_UART_TX  GPIO_PIN_11
#define PIN_UART_RX  GPIO_PIN_20
#elif M0S_DOCK
#warning "Building for M0S DOCK BL616"
#define BOARD_NAME "M0S Dock"
#include "../jtag.h"
#include "./sdc_direct.h"
//#define PIN_nCFG     GPIO_PIN_29
#define PIN_UART_TX  GPIO_PIN_21
#define PIN_UART_RX  GPIO_PIN_22
#define PIN_LED GPIO_PIN_27
#elif TANG_MEGA138KPRO
#warning "Building for TANG_MEGA138KPRO internal BL616"
#define BOARD_NAME "Mega138kPro"
#include "../jtag.h"
#include "./sdc_direct.h"
#define PIN_JTAGSEL  GPIO_PIN_10
#define PIN_UART_TX  GPIO_PIN_28
#define PIN_UART_RX  GPIO_PIN_22
#elif TANG_MEGA60K
#warning "Building for TANG_MEGA60K internal BL616"
#define BOARD_NAME "Mega60k"
#include "../jtag.h"
#include "./sdc_direct.h"
#define PIN_JTAGSEL  GPIO_PIN_28
#define PIN_UART_TX  GPIO_PIN_22
#define PIN_UART_RX  GPIO_PIN_20
#elif TANG_PRIMER25K
#warning "Building for TANG_PRIMER25K internal BL616"
#define BOARD_NAME "Primer25k"
#include "../jtag.h"
#include "./sdc_direct.h"
#define PIN_JTAGSEL  GPIO_PIN_11
#define PIN_UART_TX  GPIO_PIN_12
#define PIN_UART_RX  GPIO_PIN_22
#elif MINI20K_BL618
#warning "Building for MINI20K_BL618"
#define BOARD_NAME "Mini20k BL618"
#include "../jtag.h"
#include "./sdc_direct.h"
#define PIN_USBSEL   GPIO_PIN_26
#define PIN_nCFG     GPIO_PIN_23
#define PIN_LED      GPIO_PIN_24
#define PIN_UART_TX  GPIO_PIN_21
#define PIN_UART_RX  GPIO_PIN_22
#else
#error "No valid TANG_BOARD specified!"
#endif

static struct bflb_device_s *gpio;

#if defined(TANG_NANO20K)||defined(TANG_NANO20K_V3923)
#define PIN_JTAG_TMS GPIO_PIN_16
#define PIN_JTAG_TCK GPIO_PIN_10
#define PIN_JTAG_TDI GPIO_PIN_12
#define PIN_JTAG_TDO GPIO_PIN_14
volatile uint32_t *reg_gpio_tms = (volatile uint32_t *)0x20000904; // gpio_cfg16
volatile uint32_t *reg_gpio_tck = (volatile uint32_t *)0x200008ec; // gpio_cfg10
volatile uint32_t *reg_gpio_tdo = (volatile uint32_t *)0x200008fc; // gpio_cfg14
volatile uint32_t *reg_gpio_tdi = (volatile uint32_t *)0x200008f4; // gpio_cfg12
#elif defined(M0S_DOCK)
#define PIN_JTAG_TMS GPIO_PIN_0
#define PIN_JTAG_TCK GPIO_PIN_1
#define PIN_JTAG_TDI GPIO_PIN_3
#define PIN_JTAG_TDO GPIO_PIN_20
volatile uint32_t *reg_gpio_tms = (volatile uint32_t *)0x200008c4; // gpio_cfg0
volatile uint32_t *reg_gpio_tck = (volatile uint32_t *)0x200008c8; // gpio_cfg1
volatile uint32_t *reg_gpio_tdo = (volatile uint32_t *)0x20000914; // gpio_cfg20
volatile uint32_t *reg_gpio_tdi = (volatile uint32_t *)0x200008d0; // gpio_cfg3
#elif defined(MINI20K_BL618)
#define PIN_JTAG_TMS GPIO_PIN_16
#define PIN_JTAG_TCK GPIO_PIN_17
#define PIN_JTAG_TDI GPIO_PIN_19
#define PIN_JTAG_TDO GPIO_PIN_18
volatile uint32_t *reg_gpio_tms = (volatile uint32_t *)0x20000904; // gpio_cfg16
volatile uint32_t *reg_gpio_tck = (volatile uint32_t *)0x20000908; // gpio_cfg17
volatile uint32_t *reg_gpio_tdo = (volatile uint32_t *)0x2000090c; // gpio_cfg18
volatile uint32_t *reg_gpio_tdi = (volatile uint32_t *)0x20000910; // gpio_cfg19
#else
#define PIN_JTAG_TMS GPIO_PIN_0
#define PIN_JTAG_TCK GPIO_PIN_1
#define PIN_JTAG_TDI GPIO_PIN_3
#define PIN_JTAG_TDO GPIO_PIN_2
volatile uint32_t *reg_gpio_tms = (volatile uint32_t *)0x200008c4; // gpio_cfg0
volatile uint32_t *reg_gpio_tck = (volatile uint32_t *)0x200008c8; // gpio_cfg1
volatile uint32_t *reg_gpio_tdo = (volatile uint32_t *)0x200008cc; // gpio_cfg2
volatile uint32_t *reg_gpio_tdi = (volatile uint32_t *)0x200008d0; // gpio_cfg3
#endif

uint8_t mpsse_jtag_tms_pin(void) { return PIN_JTAG_TMS; }
uint8_t mpsse_jtag_tck_pin(void) { return PIN_JTAG_TCK; }
uint8_t mpsse_jtag_tdi_pin(void) { return PIN_JTAG_TDI; }
uint8_t mpsse_jtag_tdo_pin(void) { return PIN_JTAG_TDO; }

volatile uint32_t *reg_gpio0_31 = (volatile uint32_t *)0x20000ae4; // gpio_cfg136，Register Controlled GPIO Output Value

#define xGPIO_INT_MASK    (1<<22) // GLB_REG_GPIO_0_INT_MASK
#define xGPIO_FUNC_SWGPIO (11<<8) // SWGPIO function definition
#define xGPIO_OUTPUT_EN   (1<<6)  // GLB_REG_GPIO_0_OE
#define xGPIO_SCHMITT_EN  (1<<1)  // GLB_REG_GPIO_0_SMT
#define xGPIO_DRV_3       (3<<2)  // GLB_REG_GPIO_0_DRV_MASK GLB_REG_GPIO_0_DRV_SHIFT

uint32_t jtag_tms_cfg, jtag_tck_cfg, jtag_tdi_cfg;

// set GPIO0 (TMS), GPIO1 (TCK) and GPIO3 (TDI) as direct output mode
void mcu_hw_jtag_enter_gpio_out_mode(void) {
	jtag_tms_cfg = *reg_gpio_tms;
	jtag_tck_cfg = *reg_gpio_tck;
	jtag_tdi_cfg = *reg_gpio_tdi;
	*reg_gpio_tms = xGPIO_INT_MASK | xGPIO_FUNC_SWGPIO | xGPIO_OUTPUT_EN | xGPIO_SCHMITT_EN | xGPIO_DRV_3;
	*reg_gpio_tck = xGPIO_INT_MASK | xGPIO_FUNC_SWGPIO | xGPIO_OUTPUT_EN | xGPIO_SCHMITT_EN | xGPIO_DRV_3;
	*reg_gpio_tdi = xGPIO_INT_MASK | xGPIO_FUNC_SWGPIO | xGPIO_OUTPUT_EN | xGPIO_SCHMITT_EN | xGPIO_DRV_3;
}

// restore GPIO0 (TMS), GPIO1 (TCK) and GPIO3 (TDI) settings
void mcu_hw_jtag_exit_gpio_out_mode(void) {
	*reg_gpio_tms = jtag_tms_cfg;
	*reg_gpio_tck = jtag_tck_cfg;
	*reg_gpio_tdi = jtag_tdi_cfg;
}

static void mcu_hw_jtag_init(void);

// return info/version strings
const char *mcu_get_info(int index) {
  static const char *board_name = BOARD_NAME;
  static const char *sdk_version = "SDK " SDK_VERSION;
  static char gcc_version[32];
  
  if(index == 0)      return board_name;
  else if(index == 1) return sdk_version;
  else if(index == 2) {
    sprintf(gcc_version, "GCC %d.%d.%d", __GNUC__, __GNUC_MINOR__, __GNUC_PATCHLEVEL__);
    return gcc_version;
  }

  return NULL;
}

/* ============================================================================================= */
/* ===============                          USB                                   ============== */
/* ============================================================================================= */

// usb_host.c

#include <queue.h>
#include <hardware/bl616.h>

#define MAX_REPORT_SIZE   256
#define MAX_JS_PER_IFACE  2
#define MAX_HID_REPORT_DESC_SIZE 2048
#define XBOX_REPORT_SIZE 20

#define STATE_NONE      0 
#define STATE_DETECTED  1 
#define STATE_RUNNING   2
#define STATE_FAILED    3
#define NO_JOYSTICK 255

#define XINPUT_GAMEPAD_DPAD_UP 0x0001
#define XINPUT_GAMEPAD_DPAD_DOWN 0x0002
#define XINPUT_GAMEPAD_DPAD_LEFT 0x0004
#define XINPUT_GAMEPAD_DPAD_RIGHT 0x0008
#define XINPUT_GAMEPAD_START 0x0010
#define XINPUT_GAMEPAD_BACK 0x0020
#define XINPUT_GAMEPAD_LEFT_THUMB	0x0040
#define XINPUT_GAMEPAD_RIGHT_THUMB	0x0080
#define XINPUT_GAMEPAD_LEFT_SHOULDER 0x0100
#define XINPUT_GAMEPAD_RIGHT_SHOULDER 0x0200

static const UsbGamepadMap data_frog_pc07 =
  { "03000000100800000100000010010000", "DATA FROG PC07 Twin SNES Adapter",
    0x0810, 0x0001, 0x0110,
    2, 1, 3, 0,
    8, -1, 9,
    4, 5,
    -1, -1,
    -1, -1, -1, -1,
    0,
    1, 2, 4, 8,
    0, 1, 3, 2,
    0, 0, 0, 0,
    -1, -1,
    0, 0,
    -1, -1,
    0, 0, 0, 0,
    0, 0,
    -1, -1, -1, -1,
    0, 0, 0, 0,
    0, 0, 0, 0
  };

extern void shell_init_with_task(struct bflb_device_s *shell);

// Lookup if there is a map for current gamepad
const UsbGamepadMap *find_usb_gamepad_map(uint16_t vid,
                                          uint16_t pid,
                                          int version_optional)
{
  /*
   * Selection order:
   *   1. exact VID/PID/bcdDevice match,
   *   2. VID/PID entry with version == 0 (generic/default SDL entry),
   *   3. first VID/PID entry as a deterministic last-resort fallback.
   *
   * The old code only populated fallback when version_optional < 0.  The
   * normal caller always passes bcdDevice, so a missing exact version could
   * never fall back and the SDL map was silently disabled.
   */
  const UsbGamepadMap *first_vid_pid = NULL;
  const UsbGamepadMap *version_zero = NULL;

  for (size_t i = 0; i < kUsbGamepadMapsCount; i++)
  {
    const UsbGamepadMap *m = &kUsbGamepadMaps[i];

    if (m->vid != vid || m->pid != pid)
      continue;

    if (!first_vid_pid)
      first_vid_pid = m;

    if (!version_zero && m->version == 0)
      version_zero = m;

    if (version_optional >= 0 &&
        m->version == (uint16_t)version_optional)
      return m;
  }

  if (version_zero)
    return version_zero;

  return first_vid_pid;
}

static void show_map(const UsbGamepadMap *map) {
  char str0[8], str1[8], str2[8], str3[8];

  if(map->btn_a >= 0) sprintf(str0, " A=%d", map->btn_a); else str0[0] = '\0';
  if(map->btn_b >= 0) sprintf(str1, " B=%d", map->btn_b); else str1[0] = '\0';
  if(map->btn_x >= 0) sprintf(str2, " X=%d", map->btn_x); else str2[0] = '\0';
  if(map->btn_y >= 0) sprintf(str3, " Y=%d", map->btn_y); else str3[0] = '\0';
  usb_debugf("  buttons:%s%s%s%s", str0, str1, str2, str3);

  if(map->axis_lx >= 0 || map->axis_ly >= 0) {
    if(map->axis_lx >= 0) sprintf(str0, " LX=%d", map->axis_lx); else str0[0] = '\0';
    if(map->axis_ly >= 0) sprintf(str1, " LY=%d", map->axis_ly); else str1[0] = '\0';
    usb_debugf("  analogue axes:%s%s", str0, str1);
  }

  if(map->dpad_axis_up >= 0 || map->dpad_axis_down >= 0 ||
     map->dpad_axis_left >= 0 || map->dpad_axis_right >= 0) {
    if(map->dpad_axis_up >= 0) sprintf(str0, " U=%d", map->dpad_axis_up); else str0[0] = '\0';
    if(map->dpad_axis_down >= 0) sprintf(str1, " D=%d", map->dpad_axis_down); else str1[0] = '\0';
    if(map->dpad_axis_left >= 0) sprintf(str2, " L=%d", map->dpad_axis_left); else str2[0] = '\0';
    if(map->dpad_axis_right >= 0) sprintf(str3, " R=%d", map->dpad_axis_right); else str3[0] = '\0';
    usb_debugf("  dpad axes:%s%s%s%s", str0, str1, str2, str3);
  }
}

void set_led(int pin, int on) {
  // only M0S dock has those leds
  if(on) bflb_gpio_reset(gpio, pin);
  else   bflb_gpio_set(gpio, pin);
}

static struct usb_config {
  struct xbox_info_S {
    int index;
    int state;
    struct usbh_xbox *class;
    uint8_t *buffer;
    int nbytes;
    hid_report_t report;

    unsigned char last_state;
    unsigned char js_index;
    unsigned char last_state_btn_extra;
    uint8_t last_state_x;
    uint8_t last_state_y;

    struct usb_config *usb;
    SemaphoreHandle_t sem;
    TaskHandle_t task_handle;
#ifdef RATE_CHECK
    TickType_t rate_start;
    unsigned long rate_events;
#endif
    hid_state_t xbox_state;
    volatile uint8_t stop;
} xbox_info[CONFIG_USBHOST_MAX_XBOX_CLASS];
    
  struct hid_info_S {
    int index;
    int state;
    struct usbh_hid *class;
    uint8_t *buffer;
    int nbytes;
    hid_report_t report[MAX_JS_PER_IFACE];
    uint8_t report_count;
    struct usb_config *usb;
    SemaphoreHandle_t sem;
    TaskHandle_t task_handle;
#ifdef RATE_CHECK
    TickType_t rate_start;
    unsigned long rate_events;
#endif
    hid_state_t hid_state[MAX_JS_PER_IFACE];
    volatile uint8_t stop;
    // keyboard lock lights (bit 0 Num, 1 Caps, 2 Scroll); see led_task()
    volatile uint32_t attach;     // counts attachments of this entry
    volatile bool leds_ok;        // its only output report is the boot LED byte
    volatile uint8_t locks_sent;  // lights last set on the keyboard (0xff: not yet)
    TickType_t leds_retry;        // after a failed request: not before this
  } hid_info[CONFIG_USBHOST_MAX_HID_CLASS];
} usb_config;

USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX uint8_t hid_buffer[CONFIG_USBHOST_MAX_HID_CLASS][MAX_REPORT_SIZE];
USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX uint8_t xbox_buffer[CONFIG_USBHOST_MAX_XBOX_CLASS][XBOX_REPORT_SIZE];
// Report descriptors are fetched and parsed synchronously during enumeration,
// so one scratch buffer can be reused by every HID interface.
USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX uint8_t report_desc[MAX_HID_REPORT_DESC_SIZE];
USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX uint8_t dummy_report[20];

// Keyboard lock lights, as the core asks for them (SPI_HID_GET_LEDS, read in
// hid_handle_event() on the HID interrupt; see mcu_hw_kbd_leds()). A keyboard
// plugged in gets the core's current lights; with a core that gives none they
// stay off.
//
// Only keyboards whose report descriptor has no report IDs and whose output
// report is exactly the boot keyboard's byte of LED bits get lights. The
// SET_REPORT requests are made by one task with a private setup packet and
// payload per interface, so a slow keyboard does not hold up any input and no
// other request's setup packet is touched; it takes one EHCI queue head at a
// time (CONFIG_USB_EHCI_QH_NUM has one extra for it). A failed request is
// tried again after a second.
USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX struct usb_setup_packet led_setup[CONFIG_USBHOST_MAX_HID_CLASS];
USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX uint8_t led_payload[CONFIG_USBHOST_MAX_HID_CLASS][4];
static TaskHandle_t led_task_handle;
static volatile uint8_t core_leds;          // the lights the core last asked for

static void led_task(__attribute__((unused)) void *arg) {
  for (;;) {
    TickType_t wait = portMAX_DELAY;
    bool again = false;
    TickType_t now = xTaskGetTickCount();

    for (uint8_t idx = 0; idx < CONFIG_USBHOST_MAX_HID_CLASS; idx++) {
      struct hid_info_S *hid = &usb_config.hid_info[idx];
      uint32_t attach = hid->attach;
      struct usbh_hid *class = hid->class;
      if (!hid->leds_ok || hid->stop || hid->state != STATE_DETECTED ||
          !class || !class->hport)
        continue;
      uint8_t want = core_leds;
      if (want == hid->locks_sent) {
        hid->leds_retry = 0;
        continue;
      }
      if (hid->leds_retry && (int32_t)(hid->leds_retry - now) > 0) {
        TickType_t left = hid->leds_retry - now;
        if (left < wait) wait = left;
        continue;
      }

      struct usb_setup_packet *setup = &led_setup[idx];
      setup->bmRequestType = USB_REQUEST_DIR_OUT | USB_REQUEST_CLASS | USB_REQUEST_RECIPIENT_INTERFACE;
      setup->bRequest = HID_REQUEST_SET_REPORT;
      setup->wValue = 0x0200;                  // output report, no report ID
      setup->wIndex = class->intf;
      setup->wLength = 1;
      led_payload[idx][0] = want;
      int ret = usbh_control_transfer(class->hport, setup, led_payload[idx]);
      usb_debugf("HID client #%d: lock lights %02x (%d)", idx, want, ret);

      if (hid->attach != attach)               // unplugged meanwhile
        continue;
      if (ret >= 0) {
        hid->locks_sent = want;
        hid->leds_retry = 0;
      } else {
        // the keyboard may or may not have taken it: send again later
        hid->locks_sent = 0xff;
        hid->leds_retry = xTaskGetTickCount() + pdMS_TO_TICKS(1000);
        if (!hid->leds_retry) hid->leds_retry = 1;
        // CherryUSB's EHCI submit marks the urb busy before it allocates a
        // queue head and leaves it so when there is none, which refuses every
        // later control transfer to this keyboard. With the port's mutex held
        // no control transfer is in flight, so the mark can be cleared.
        if ((ret == -USB_ERR_BUSY || ret == -USB_ERR_NOMEM) &&
            hid->attach == attach && class->hport) {
          usb_osal_mutex_take(class->hport->mutex);
          class->hport->ep0_urb.errorcode = 0;
          usb_osal_mutex_give(class->hport->mutex);
        }
      }
      again = true;                            // look at every entry again
    }
    if (!again)
      ulTaskNotifyTake(pdTRUE, wait);
  }
}

static void leds_wake(void) {
  if (led_task_handle)
    xTaskNotifyGive(led_task_handle);
}

// every keyboard with lights follows core_leds; led_task compares it with
// what each one was last sent
void mcu_hw_kbd_leds(uint8_t leds) {
  core_leds = leds & 0x07;
  leds_wake();
}

uint8_t byteScaleAnalog(int16_t xbox_val)
{
  // Scale the xbox value from [-32768, 32767] to [1, 255]
  // Offset by 32768 to get in range [0, 65536], then divide by 256 to get in range [1, 255]
  uint8_t scale_val = (xbox_val + 32768) / 256;
  if (scale_val == 0) return 1;
  return scale_val;
}

void usbh_hid_callback(void *arg, int nbytes) {
  struct hid_info_S *hid = (struct hid_info_S *)arg;

  xSemaphoreGiveFromISR(hid->sem, NULL);
  hid->nbytes = nbytes;
}  

void usbh_xbox_callback(void *arg, int nbytes) {
  struct xbox_info_S *xbox = (struct xbox_info_S *)arg;
    xSemaphoreGiveFromISR(xbox->sem, NULL);
    xbox->nbytes = nbytes;
}  

bool mcu_hw_hid_present(void) {
  struct usb_config *usb = &usb_config;

  for (int i = 0; i < CONFIG_USBHOST_MAX_HID_CLASS; i++) {
    struct hid_info_S *hid = &usb->hid_info[i];
    if (hid->state != STATE_DETECTED)
      continue;

    for (uint8_t report = 0; report < hid->report_count; report++) {
      if (hid->report[report].type == REPORT_TYPE_KEYBOARD ||
          hid->report[report].type == REPORT_TYPE_JOYSTICK)
        return true;
    }
  }

  for (int i = 0; i < CONFIG_USBHOST_MAX_XBOX_CLASS; i++) {
    if(usb->xbox_info[i].state == STATE_DETECTED)
      return true;
  }

  return false;
}


static void xbox_parse(struct xbox_info_S *xbox) {

  // verify length field
  if(xbox->buffer[0] != 0 || xbox->buffer[1] != 20)
    return;

  uint16_t wButtons = xbox->buffer[3] << 8 | xbox->buffer[2];

  // build new state
  unsigned char state =
    ((wButtons & XINPUT_GAMEPAD_DPAD_UP) ? 0x08 : 0x00) |
    ((wButtons & XINPUT_GAMEPAD_DPAD_DOWN) ? 0x04 : 0x00) |
    ((wButtons & XINPUT_GAMEPAD_DPAD_LEFT) ? 0x02 : 0x00) |
    ((wButtons & XINPUT_GAMEPAD_DPAD_RIGHT) ? 0x01 : 0x00) |
    ((wButtons & 0xf000) >> 8); // Y, X, B, A

  // build extra button new state
  unsigned char state_btn_extra =
    ((wButtons & XINPUT_GAMEPAD_LEFT_SHOULDER) ? 0x01 : 0x00) |
    ((wButtons & XINPUT_GAMEPAD_RIGHT_SHOULDER) ? 0x02 : 0x00) |
    ((wButtons & XINPUT_GAMEPAD_BACK) ? 0x04 : 0x00) |
    ((wButtons & XINPUT_GAMEPAD_START) ? 0x08 : 0x00) |
    ((wButtons & XINPUT_GAMEPAD_LEFT_THUMB) ? 0x40 : 0x00) |
    ((wButtons & XINPUT_GAMEPAD_RIGHT_THUMB) ? 0x80 : 0x00);

  // build analog stick x,y state
  int16_t sThumbLX = xbox->buffer[7] << 8 | xbox->buffer[6];
  int16_t sThumbLY = xbox->buffer[9] << 8 | xbox->buffer[8];
  uint8_t ax = byteScaleAnalog(sThumbLX);
  uint8_t ay = ~byteScaleAnalog(sThumbLY);

  // map analog stick directions to digital
  if (ax > 0xc0) state |= 0x01;
  if (ax < 0x40) state |= 0x02;
  if (ay > 0xc0) state |= 0x04;
  if (ay < 0x40) state |= 0x08;

  // submit if state has changed
  if(state != xbox->last_state ||
    state_btn_extra != xbox->last_state_btn_extra ||
    ax != xbox->last_state_x ||
    ay != xbox->last_state_y) {

    xbox->last_state = state;
    xbox->last_state_btn_extra = state_btn_extra;
    xbox->last_state_x = ax;
    xbox->last_state_y = ay;
    usb_debugf("XBOX Joy%d: B %02x EB %02x X %02x Y %02x", xbox->js_index, state, state_btn_extra, ax, ay);

    hid_joystick_push(xbox->js_index, state, ax, ay, state_btn_extra);
  }
}

// each HID client gets itws own thread which submits urbs
// and waits for the interrupt to succeed
static void usbh_hid_client_thread(void *argument) {
  struct hid_info_S *hid = (struct hid_info_S *)argument;

  usb_debugf("HID client #%d: thread started", hid->index);

  uint16_t vendor_id = hid->class->hport->device_desc.idVendor;
  uint16_t product_id = hid->class->hport->device_desc.idProduct;
  uint16_t version_id = hid->class->hport->device_desc.bcdDevice;

  usb_debugf("idVendor: 0x%04x          ", vendor_id);
  usb_debugf("idProduct: 0x%04x         ", product_id);
  usb_debugf("bcdDevice(version): 0x%04x         ", version_id);
  usb_debugf("report type: 0x%04x          ", hid->report[0].type);

  const UsbGamepadMap *map;
  size_t len = 0;
  for (uint8_t i = 0; i < hid->report_count; i++) {
    size_t report_len = hid->report[i].report_size +
        (hid->report[i].report_id_present ? 1 : 0);
    if (report_len > len)
      len = report_len;
  }
  if (len == 0 || len > sizeof(hid_buffer[0])) {
    usb_debugf("HID client #%d: input report too large (%u bytes)",
               hid->index, (unsigned int)len);
    hid->task_handle = NULL;
    vTaskDelete(NULL);
    return;
  }

  for (uint8_t i = 0; i < hid->report_count; i++) {
    if (hid->report[i].type != REPORT_TYPE_JOYSTICK)
      continue;

    usb_debugf("HID client #%d: trying to allocate joystick", hid->index);
    hid->hid_state[i].joystick.js_index = hid_allocate_joystick();
    usb_debugf("  -> joystick %d", hid->hid_state[i].joystick.js_index);

    map = find_usb_gamepad_map(vendor_id, product_id, version_id);
    if (map) {
      if (hid->report_count > 1 &&
          hid->report[1].type == REPORT_TYPE_JOYSTICK &&
          map->vid == 0x0810 && map->pid == 0x0001)
        map = &data_frog_pc07;

      usb_debugf("Found gamepad map: %s (VID=%04x PID=%04x VER=%04x)",
                 map->name, map->vid, map->pid, map->version);
      hid->report[i].map = map;
      hid->report[i].map_found = 1;
      hid->report[i].map_checked = 1;
    } else {
      usb_debugf("No map for VID=%04x PID=%04x, VERSION=%04x",
                 vendor_id, product_id, version_id);
      hid->report[i].map = NULL;
      hid->report[i].map_found = 0;
      hid->report[i].map_checked = 1;
    }
  }

  uint32_t hid_interval_ms;
  if (hid->class->hport->speed == USB_SPEED_HIGH) {
      /* HS */
      hid_interval_ms = (0x01 << (hid->class->intin->bInterval - 1)) * 125 / 1000;
  } else {
      /* LS/FS */
      hid_interval_ms = hid->class->intin->bInterval;
  }
  usb_debugf("USB hid_interval: %dms", hid->class->intin->bInterval);

  usbh_int_urb_fill(&hid->class->intin_urb,
                    hid->class->hport,
                    hid->class->intin,
                    hid->buffer, len,
                    0,
                    usbh_hid_callback, hid);

  if (hid->class->hport->device_desc.idVendor == 0x2dc8 && hid->class->hport->device_desc.idProduct == 0x3105) {
    usb_debugf("8BitDo Retro Mechanical Keyboard detected");

  }

  if (hid->class->hport->device_desc.idVendor == 0x2563 && hid->class->hport->device_desc.idProduct == 0x0575) {
    usb_debugf("SHANWAN gamepad detected in bootstrap mode - triggering switch to HID mode");

    // Sending GET_REPORT to initiate 0079:181c
    uint8_t dummy_report[27];
    int ret = usbh_hid_get_report(hid->class,
                                  1, // INPUT report
                                  0, // Report ID = 0
                                  dummy_report,
                                  27); // report size

    usb_debugf("GET_REPORT ret=%d - device should reenumerate as 0079:181c", ret);
  }

  usb_debugf("HID client #%d: entering hid thread loop", hid->index);

  while (1) {
    if (hid->stop)
      break;
    if (!hid->class->hport || !hid->class->hport->connected)
      break;

    usbh_int_urb_fill(&hid->class->intin_urb,
                      hid->class->hport,
                      hid->class->intin,
                      hid->buffer, len,
                      0,
                      usbh_hid_callback, hid);

    int ret = usbh_submit_urb(&hid->class->intin_urb);

    if (hid->stop)
      break;

    if (ret < 0) {
      if (ret == -USB_ERR_NODEV || ret == -USB_ERR_NOTCONN)
        break;

      if (ret != -USB_ERR_TIMEOUT)
        usb_debugf("HID client #%d: submit failed, %d", hid->index, ret);

      // CherryUSB's EHCI submit marks the urb busy before it allocates a
      // queue head and leaves it so when there is none, which would refuse
      // every later submit; the urb is not in flight, so clear the mark.
      if (ret == -USB_ERR_NOMEM)
        hid->class->intin_urb.errorcode = 0;

      vTaskDelay(pdMS_TO_TICKS(10));
      continue;
    }

    if (xSemaphoreTake(hid->sem, portMAX_DELAY) != pdTRUE) {
      if (hid->stop)
        break;

    usbh_kill_urb(&hid->class->intin_urb);
    continue;
    }

    if (hid->stop)
      break;

    if (hid->nbytes > 0) {
      if (!hid->report[0].report_id_present) {
        hid_parse(&hid->report[0], &hid->hid_state[0],
                  hid->buffer, hid->nbytes);
      }
      else if (hid->nbytes > 0) {
        for (uint8_t i = 0; i < hid->report_count; i++) {
          uint16_t report_len = hid->report[i].report_size +
              (hid->report[i].report_id_present ? 1 : 0);
          bool rii_media_report =
              hid->class->hport->device_desc.idVendor == 0x1997 &&
              hid->class->hport->device_desc.idProduct == 0x2433 &&
              hid->report[i].type == REPORT_TYPE_MOUSE &&
              hid->nbytes == 3 &&
              hid->buffer[0] != hid->report[i].report_id;
          if (hid->report[i].report_id_present &&
              ((hid->buffer[0] == hid->report[i].report_id &&
                (size_t)hid->nbytes >= report_len) ||
               rii_media_report))
            hid_parse(&hid->report[i], &hid->hid_state[i],
                      hid->buffer, rii_media_report ? hid->nbytes : report_len);
        }
      }
    }

    hid->nbytes = 0;

#ifdef RATE_CHECK
    hid->rate_events++;
    if (!(hid->rate_events % 100)) {
      float ms_since_start = (xTaskGetTickCount() - hid->rate_start) * portTICK_PERIOD_MS;
      usb_debugf("Rate = %f events/sec", 1000 * hid->rate_events / ms_since_start);
    }
#endif

  /* wait for next interval */
  vTaskDelay(pdMS_TO_TICKS(hid_interval_ms));
  }

  usb_debugf("HID client #%d: stopping", hid->index);
  for (uint8_t i = 0; i < hid->report_count; i++) {
    if (hid->report[i].type == REPORT_TYPE_KEYBOARD)
      kbd_release_all(&hid->hid_state[i].kbd);
    // js_index shares its byte with the state of other report types
    if (hid->report[i].type == REPORT_TYPE_JOYSTICK &&
        hid->hid_state[i].joystick.js_index != NO_JOYSTICK) {
      hid_release_joystick(hid->hid_state[i].joystick.js_index);
      hid->hid_state[i].joystick.js_index = NO_JOYSTICK;
    }
  }
  hid->task_handle = NULL;
  vTaskDelete(NULL);
}

// four xbox data packets
uint8_t xbox_ep2_packets[4][3] = {{0x01, 0x03, 0x02}, // Set LEDs to mode 0x02 (player indicator 1)
                                  {0x02, 0x08, 0x03}, // Accessory / security handshake step (flag 0x03)
                                  {0x01, 0x03, 0x02}, // Set LEDs to mode 0x02 (player indicator 1)
                                  {0x01, 0x03, 0x06}};// Set LEDs to mode 0x06 (rotating pattern)

static void xbox_init(struct xbox_info_S *xbox) {
  for (int i = 0; i < 4; i++) {
      usbh_int_urb_fill(&xbox->class->intout_urb,
          xbox->class->hport,
          xbox->class->intout,
          xbox_ep2_packets[i], 3,
          0, usbh_xbox_callback, xbox);
      int ret = usbh_submit_urb(&xbox->class->intout_urb);
      if (ret < 0)
      usb_debugf("XBOX FATAL: submit EP2 failed %d", ret);
      else
          xSemaphoreTake(xbox->sem, 0xffffffffUL);    // wait for callback to finish
  }
}

/**
 * @brief Retrieves a USB string descriptor
 * This function is responsible for retrieving the USB string descriptor
 * @param hport Pointer to the USB hub port structure.
 * @param index Index of the string descriptor to retrieve.
 * @param output Pointer to the buffer where the retrieved descriptor will be stored.
 * @param length Length of the string to receive.
 * @return On success will return 0, and others indicate fail.
*/
int usbh_get_string_desc_mod(struct usbh_hubport *hport, uint8_t index, uint8_t *output, uint16_t length)
{
    struct usb_setup_packet *setup = hport->setup;
    int ret;

    setup->bmRequestType = USB_REQUEST_DIR_IN | USB_REQUEST_STANDARD | USB_REQUEST_RECIPIENT_DEVICE;
    setup->bRequest = USB_REQUEST_GET_DESCRIPTOR;
    setup->wValue = (uint16_t)((USB_DESCRIPTOR_TYPE_STRING << 8) | index);
    setup->wIndex = 0x0409;
    setup->wLength = length;

    ret = usbh_control_transfer(hport, setup, output);
    if (ret < 0) {
        return ret;
    }
    return 0;
}

int xpad_start_xbox_360(struct usbh_hubport *hport, uint8_t *buffer) {
  struct usb_setup_packet *setup;
  int ret;

  if ((ret = usbh_get_string_desc_mod(hport, 2, buffer,2)) < 0)
    usb_debugf("XBOX: init get_string_desc #1 failed", ret);

  if ((ret = usbh_get_string_desc_mod(hport, 2, buffer,32)) < 0)
    usb_debugf("XBOX: init get_string_desc #2 failed", ret);

  setup = hport->setup;

  //QUIRK_360_START_PKT_1
  setup->bmRequestType = USB_REQUEST_DIR_IN | USB_REQUEST_CLASS | USB_REQUEST_RECIPIENT_INTERFACE;
  setup->bRequest = 0x01;
  setup->wValue = 0x0100;
  setup->wIndex = 0x0000;
  setup->wLength = 0x20;
  if ((ret = usbh_control_transfer(hport, setup, buffer)) < 0)
      usb_debugf("XBOX: init packet #1 failed", ret);

  //QUIRK_360_START_PKT_2
  setup->bmRequestType = USB_REQUEST_DIR_IN | USB_REQUEST_CLASS | USB_REQUEST_RECIPIENT_INTERFACE;
  setup->bRequest = 0x01;
  setup->wValue = 0x0000;
  setup->wIndex = 0x0000;
  setup->wLength = 0x08;
  if ((ret = usbh_control_transfer(hport, setup, buffer)) < 0)
      usb_debugf("XBOX: init packet #2 failed", ret);

  //QUIRK_360_START_PKT_3
  setup->bmRequestType = USB_REQUEST_DIR_IN | USB_REQUEST_CLASS | USB_REQUEST_RECIPIENT_DEVICE;
  setup->bRequest = 0x01;
  setup->wValue = 0x0000;
  setup->wIndex = 0x0000;
  setup->wLength = 0x04;
  if ((ret = usbh_control_transfer(hport, setup, buffer)) < 0)
      usb_debugf("XBOX: init packet #3 failed", ret);

  return 0;
}

// ... and XBOX clients as well
static void usbh_xbox_client_thread(void *argument) {
  struct xbox_info_S *xbox = (struct xbox_info_S *)argument;
  int ret = 0;
  const UsbGamepadMap *map;

  usb_debugf("XBOX client #%d: thread started", xbox->index);

  uint16_t vendor_id = xbox->class->hport->device_desc.idVendor;
  uint16_t product_id = xbox->class->hport->device_desc.idProduct;
  uint16_t version_id = xbox->class->hport->device_desc.bcdDevice;

  usb_debugf("idVendor: 0x%04x          ", vendor_id);
  usb_debugf("idProduct: 0x%04x         ", product_id);
  usb_debugf("bcdDevice(version): 0x%04x         ", version_id);
  usb_debugf("report type: 0x%04x          ", xbox->report.type);

  // Send initialization packets
  for (int i = 0; i < CONFIG_USBHOST_MAX_XBOX_CLASS; i++) {
  if ((ret = xpad_start_xbox_360(xbox->class->hport, xbox->buffer)) < 0) {
      usb_debugf("XBOX: init packet %d failed: %d", i, ret);
     }
   }

  // Some third-party controllers Xbox 360-style controllers require this message to finish initialization.
  struct usb_setup_packet setup;

  setup.bmRequestType = USB_REQUEST_DIR_IN | USB_REQUEST_VENDOR | USB_REQUEST_RECIPIENT_INTERFACE;
  setup.bRequest      = 0x01;  // similar to HID_REQUEST_GET_REPORT
  setup.wValue        = 0x0100;
  setup.wIndex        = 0x0000;
  setup.wLength       = sizeof(dummy_report);
  ret = usbh_control_transfer(xbox->class->hport, &setup, dummy_report);

  xbox_init(xbox);
  usb_debugf("XBOX client #%d: all init packets sent", xbox->index);

  // lookup for VID/PID/Version
  map = find_usb_gamepad_map(vendor_id, product_id, version_id);

  if (map) {
    usb_debugf("Found gamepad map: %s (VID=%04x PID=%04x VER=%04x)",
                map->name, map->vid, map->pid, map->version);
    show_map(map);

    xbox->report.map = map;
    xbox->report.map_found = 1;
    xbox->report.map_checked = 1;
  } 
  else {
    usb_debugf("No map for VID=%04x PID=%04x, VERSION=%04x", vendor_id, product_id, version_id);
    xbox->report.map = NULL;
    xbox->report.map_found = 0;
    xbox->report.map_checked = 1;
  }

  uint32_t hid_interval_ms;
  if (xbox->class->hport->speed == USB_SPEED_HIGH) {
      /* HS */
      hid_interval_ms = (0x01 << (xbox->class->intin->bInterval - 1)) * 125 / 1000;
  } else {
      /* LS/FS */
      hid_interval_ms = xbox->class->intin->bInterval;
  }
  usb_debugf("USB XBOX hid_interval: %dms", xbox->class->intin->bInterval);

  while(1) {
    if (xbox->stop)
      break;

    if (!xbox->class->hport || !xbox->class->hport->connected)
      break;

    usbh_int_urb_fill(&xbox->class->intin_urb, 
                    xbox->class->hport, 
                    xbox->class->intin, 
                    xbox->buffer, XBOX_REPORT_SIZE,
                    0,
                    usbh_xbox_callback, xbox);

    int ret = usbh_submit_urb(&xbox->class->intin_urb);

    if (xbox->stop)
      break;

    if (ret < 0) {
      if (ret == -USB_ERR_NODEV || ret == -USB_ERR_NOTCONN)
        break;

      if (ret != -USB_ERR_TIMEOUT)
        usb_debugf("HID client #%d: submit failed, %d", xbox->index, ret);

      vTaskDelay(pdMS_TO_TICKS(10));
      continue;
    }

    if (xSemaphoreTake(xbox->sem, portMAX_DELAY) != pdTRUE) {
      if (xbox->stop)
        break;

    usbh_kill_urb(&xbox->class->intin_urb);
    continue;
    }

    if (xbox->stop)
      break;

    if(xbox->nbytes == XBOX_REPORT_SIZE)
      xbox_parse(xbox);

    xbox->nbytes = 0;

#ifdef RATE_CHECK
    xbox->rate_events++;
    if(!(xbox->rate_events % 100)) {
     float ms_since_start = (xTaskGetTickCount() - xbox->rate_start) * portTICK_PERIOD_MS;
     usb_debugf("Rate = %f events/sec",  1000 * xbox->rate_events /  ms_since_start);
    }    
#endif
  /* wait for next interval */
  vTaskDelay(pdMS_TO_TICKS(hid_interval_ms));
  }

  usb_debugf("XBOX client #%d: stopping", xbox->index);
  xbox->task_handle = NULL;
  vTaskDelete(NULL);
}

void usbh_hid_run(struct usbh_hid *hid_class)
{
  struct usb_config *usb = &usb_config;

  uint8_t i = hid_class->minor;

  const char *driver_name = hid_class->hport->config.intf[hid_class->intf].class_driver->driver_name;
  debugf("New Path - connected - Driver name: %s intf: %d minor: %u rep_size: %u", hid_class->hport->config.intf[hid_class->intf].class_driver->driver_name, i, hid_class->minor, hid_class->report_size);

    // request status (currently only dummy data, will return 0x5c, 0x42)
    // in the long term the core is supposed to return its HID demands
    // (keyboard matrix type, joystick type and number, ...)
    mcu_hw_spi_begin();
    mcu_hw_spi_tx_u08(SPI_TARGET_HID);
    mcu_hw_spi_tx_u08(SPI_HID_STATUS);
    mcu_hw_spi_tx_u08(0x00);
    usb_debugf("HID status #0: %02x", mcu_hw_spi_tx_u08(0x00));
    usb_debugf("HID status #1: %02x", mcu_hw_spi_tx_u08(0x00));
    mcu_hw_spi_end();

  if (driver_name && strcmp(driver_name, "hid") == 0) {
    usb->hid_info[i].class = hid_class;

    usb_debugf("NEW HID %d", i);
    struct hid_info_S *hid = &usb->hid_info[i];
    memset(hid->report, 0, sizeof(hid->report));
    memset(hid->hid_state, 0, sizeof(hid->hid_state));
    hid->report_count = 0;
    for (uint8_t report = 0; report < MAX_JS_PER_IFACE; report++)
      hid->hid_state[report].joystick.js_index = NO_JOYSTICK;

    if (hid_class->report_size > sizeof(report_desc)) {
      usb_debugf("HID report descriptor too large (%u bytes)",
                 hid_class->report_size);
      usb->hid_info[i].state = STATE_FAILED;
      return;
    }

    int rep_desc = usbh_hid_get_report_descriptor(
      hid_class, report_desc, hid_class->report_size);
    if (rep_desc < 0)
    {
      usb_debugf("usbh_hid_get_report_descriptor issue");
      usb->hid_info[i].state = STATE_FAILED;
      return;
    }

    // Some device return broken hid descriptor reports. Just like the Linux
    // kernel we replace these.
    fix_report_descriptor(hid_class->hport->device_desc.idVendor,
			  hid_class->hport->device_desc.idProduct,
			  hid_class->hport->device_desc.bcdDevice,
              report_desc, hid_class->report_size);

    uint16_t report_bytes = 0;
    bool project_report_parsed = parse_report_descriptor(
        report_desc, hid_class->report_size, &hid->report[0], &report_bytes);
    if (project_report_parsed) {
      hid->report_count = 1;
      if (hid->report[0].type == REPORT_TYPE_JOYSTICK &&
          report_bytes < hid_class->report_size) {
        uint16_t second_report_bytes = 0;
        if (parse_report_descriptor(report_desc + report_bytes,
                                    hid_class->report_size - report_bytes,
                                    &hid->report[1], &second_report_bytes) &&
            hid->report[1].type == REPORT_TYPE_JOYSTICK) {
          hid->report_count = 2;
          usb_debugf("Found second joystick report descriptor");
        }
      }
    }
    if (!project_report_parsed) {
      usb->hid_info[i].state = STATE_FAILED;
      return;
    }

    usb->hid_info[i].stop = 0;
    usb->hid_info[i].attach++;
    usb->hid_info[i].locks_sent = 0xff;      // not yet set
    usb->hid_info[i].leds_retry = 0;
    usb->hid_info[i].leds_ok = hid->report[0].type == REPORT_TYPE_KEYBOARD &&
      !hid->report[0].report_id_present &&
      hid_leds_boot_layout(report_desc, hid_class->report_size);
    usb->hid_info[i].state = STATE_DETECTED;
    menu_notify(MENU_EVENT_NONE);
    if (usb->hid_info[i].leds_ok) {
      if (!led_task_handle)
        xTaskCreate(led_task, (char *)"led_task", 512, NULL, configMAX_PRIORITIES - 4, &led_task_handle);
      leds_wake();
    }
  }

  xTaskCreate(usbh_hid_client_thread, (char *)"hid_task", 1024,
              &usb->hid_info[i], configMAX_PRIORITIES - 3, &usb->hid_info[i].task_handle);
}

void usbh_hid_stop(struct usbh_hid *hid_class)
{
  uint8_t i = hid_class->minor;
  usb_config.hid_info[i].stop = 1;
  usb_config.hid_info[i].leds_ok = false;
  usb_config.hid_info[i].attach++;

  for (uint8_t report = 0;
       report < usb_config.hid_info[i].report_count; report++) {
    // js_index shares its byte with the state of other report types
    if (usb_config.hid_info[i].report[report].type == REPORT_TYPE_JOYSTICK &&
        usb_config.hid_info[i].hid_state[report].joystick.js_index !=
        NO_JOYSTICK) {
      hid_release_joystick(
          usb_config.hid_info[i].hid_state[report].joystick.js_index);
      usb_config.hid_info[i].hid_state[report].joystick.js_index =
          NO_JOYSTICK;
    }
  }
  usb_config.hid_info[i].state = STATE_NONE;
  menu_notify(MENU_EVENT_NONE);
}

void usbh_xbox_run(struct usbh_xbox *xbox_class) {
  struct usb_config *usb = &usb_config;

  uint8_t i = xbox_class->minor;

  const char *driver_name = xbox_class->hport->config.intf[xbox_class->intf].class_driver->driver_name;
  debugf("New Path - connected - XBOX Driver name: %s intf: %d minor: %u", xbox_class->hport->config.intf[xbox_class->intf].class_driver->driver_name, i, xbox_class->minor);

  if (driver_name && strcmp(driver_name, "xbox") == 0) {

    usb->xbox_info[i].class = xbox_class;

    usb_debugf("NEW XBOX HID %d", i);
    memset(&usb->xbox_info[i].report, 0, sizeof(usb->xbox_info[i].report));
    usb->xbox_info[i].last_state = 0;
    usb->xbox_info[i].last_state_btn_extra = 0;
    usb->xbox_info[i].last_state_x = 0;
    usb->xbox_info[i].last_state_y = 0;
    usb->xbox_info[i].js_index = hid_allocate_joystick();

#if 0   // don't try to read HID report descriptor as it's not used/parsed, anyway
  int rep_desc = usbh_hid_get_report_descriptor(xbox_class, report_desc, 1024);
    if (rep_desc < 0) {
      usb_debugf("usbh_hid_get_report_descriptor issue");
      usb->xbox_info[i].state = STATE_FAILED;
      return;
    }
#endif
    
    usb->xbox_info[i].stop = 0;
    usb->xbox_info[i].state = STATE_DETECTED;
    menu_notify(MENU_EVENT_NONE);
  }

  xTaskCreate(usbh_xbox_client_thread, (char *)"xbox_task", 2048,
	      &usb->xbox_info[i], configMAX_PRIORITIES-3, &usb->xbox_info[i].task_handle );
}

void usbh_xbox_stop(struct usbh_xbox *xbox_class) {
  uint8_t i = xbox_class->minor;
  usb_config.xbox_info[i].stop = 1;

  if (usb_config.xbox_info[i].js_index != NO_JOYSTICK) {
    hid_release_joystick(usb_config.xbox_info[i].js_index);
    usb_config.xbox_info[i].js_index = NO_JOYSTICK;
  }

  usb_config.xbox_info[i].state = STATE_NONE;
  menu_notify(MENU_EVENT_NONE);
}

static struct bflb_device_s *usb_host_dev;
void usb_jtag_programmer(void);

void usb_host(void) {

  usb_debugf("init usb hid host");

  usb_host_dev = bflb_device_get_by_name(BFLB_NAME_USB_V2);
  if (!usb_host_dev) {
      usb_debugf("usb device not found");
      return;
  }

  // initialize all HID info entries
  for(int i=0;i<CONFIG_USBHOST_MAX_HID_CLASS;i++) {
    usb_config.hid_info[i].index = i;
    usb_config.hid_info[i].state = 0;
    usb_config.hid_info[i].buffer = hid_buffer[i];      
    usb_config.hid_info[i].usb = &usb_config;
    usb_config.hid_info[i].sem = xSemaphoreCreateBinary();
  }
  
  // initialize all XBOX info entries
  for(int i=0;i<CONFIG_USBHOST_MAX_XBOX_CLASS;i++) {
    usb_config.xbox_info[i].index = i;
    usb_config.xbox_info[i].state = 0;
    usb_config.xbox_info[i].js_index = NO_JOYSTICK;
    usb_config.xbox_info[i].buffer = xbox_buffer[i];
    usb_config.xbox_info[i].usb = &usb_config;
    usb_config.xbox_info[i].sem = xSemaphoreCreateBinary();
  }

  usbh_initialize(0, usb_host_dev->reg_base, NULL);
}

uint8_t usbh_get_hport_active_config_index(struct usbh_hubport *hport)
{
    (void)hport;
    return 0;
}

/* ============================================================================================= */
/* ===============                          SPI                                   ============== */
/* ============================================================================================= */

extern TaskHandle_t com_task_handle;
static SemaphoreHandle_t spi_sem;
static struct bflb_device_s *spi_dev;

#if defined(M0S_DOCK)
  #define SPI_PIN_CSN   GPIO_PIN_12
  #define SPI_PIN_SCK   GPIO_PIN_13
  #define SPI_PIN_MISO  GPIO_PIN_10
  #define SPI_PIN_MOSI  GPIO_PIN_11
  #define SPI_PIN_IRQ   GPIO_PIN_14
#elif defined(TANG_NANO20K)
  #define SPI_PIN_CSN   GPIO_PIN_0  /* out SPI_CSn */
  #define SPI_PIN_SCK   GPIO_PIN_1  /* out SPI_SCLK */
  #define SPI_PIN_MISO  GPIO_PIN_2  /* in  SPI_DIR, CHIP_EN, 10K PD*/
  #define SPI_PIN_MOSI  GPIO_PIN_3  /* out SPI_DAT */
  #define SPI_PIN_IRQ   GPIO_PIN_13 /* in  UART RX, crossed */
#elif defined(TANG_NANO20K_V3923)
  #define SPI_PIN_CSN   GPIO_PIN_0  /* out SPI_CSn */
  #define SPI_PIN_SCK   GPIO_PIN_1  /* out SPI_SCLK */
  #define SPI_PIN_MISO  GPIO_PIN_30 /* in  SPI_DIR */
  #define SPI_PIN_MOSI  GPIO_PIN_27 /* out SPI_DAT */
  #define SPI_PIN_IRQ   GPIO_PIN_13 /* in  UART RX, crossed */
#elif defined(TANG_CONSOLE60K)
  #define SPI_PIN_CSN   GPIO_PIN_0 /* out TMS */
  #define SPI_PIN_SCK   GPIO_PIN_1 /* out TCK 4K7 PD SOM */
  #define SPI_PIN_MISO  GPIO_PIN_2 /* in  TDO, CHIP_EN 3K3 PD */
  #define SPI_PIN_MOSI  GPIO_PIN_3 /* out TDI */
  #define SPI_PIN_IRQ   GPIO_PIN_27/* in  UART RX, crossed */
  #define SPI_FREQUENCY 12000000   /* actually results in 13.3333MHz*/
#elif defined(TANG_MEGA138KPRO)
  #define SPI_PIN_CSN   GPIO_PIN_0 /* out TMS */
  #define SPI_PIN_SCK   GPIO_PIN_1 /* out TCK */
  #define SPI_PIN_MISO  GPIO_PIN_2 /* in  TDO, CHIP_EN 4K7 PD */
  #define SPI_PIN_MOSI  GPIO_PIN_3 /* out TDI */
  #define SPI_PIN_IRQ   GPIO_PIN_11/* in  UART RX, crossed */
  // requesting 20Mhz on the Tang Mega actually results in 26.67MHz
  // which doesn't seem to work together with the 4k7 pulldown
  #define SPI_FREQUENCY 12000000   /* actually results in 13.3333MHz*/
#elif defined(TANG_MEGA60K)
  #define SPI_PIN_CSN   GPIO_PIN_0 /* out TMS */
  #define SPI_PIN_SCK   GPIO_PIN_1 /* out TCK */
  #define SPI_PIN_MISO  GPIO_PIN_2 /* in  TDO, CHIP_EN */
  #define SPI_PIN_MOSI  GPIO_PIN_3 /* out TDI */
  #define SPI_PIN_IRQ   GPIO_PIN_27/* in  UART RX, crossed */
  #define SPI_FREQUENCY 12000000   /* actually results in 13.3333MHz*/
#elif defined(TANG_PRIMER25K)
  #define SPI_PIN_CSN   GPIO_PIN_0 /* out TMS */
  #define SPI_PIN_SCK   GPIO_PIN_1 /* out TCK */
  #define SPI_PIN_MISO  GPIO_PIN_2 /* in  TDO, CHIP_EN */
  #define SPI_PIN_MOSI  GPIO_PIN_3 /* out TDI */
  #define SPI_PIN_IRQ   GPIO_PIN_10/* in  UART RX, crossed */
  #define SPI_FREQUENCY 12000000   /* actually results in 13.3333MHz*/
#elif defined(MINI20K_BL618)
  #define SPI_PIN_CSN   GPIO_PIN_28 /* out */
  #define SPI_PIN_SCK   GPIO_PIN_29 /* out */
  #define SPI_PIN_MISO  GPIO_PIN_30 /* in  */
  #define SPI_PIN_MOSI  GPIO_PIN_31 /* out */
  #define SPI_PIN_IRQ   GPIO_PIN_27 /* in  */
  #define SPI_FREQUENCY 12000000   /* actually results in 13.3333MHz*/
#endif

#ifndef SPI_FREQUENCY
#define SPI_FREQUENCY 20000000   /* default SPI clock is 20 MHz, actually 26Mhz ! */
#endif

void spi_isr(uint8_t pin) {
  if (pin == SPI_PIN_IRQ) {
    // disable further interrupts until thread has processed the current message
    bflb_irq_disable(gpio->irq_num);

    if(com_task_handle) {    
      BaseType_t xHigherPriorityTaskWoken = pdFALSE;
      vTaskNotifyGiveFromISR( com_task_handle, &xHigherPriorityTaskWoken );
      portYIELD_FROM_ISR( xHigherPriorityTaskWoken );
    }
  }
}

static void mcu_hw_spi_init(void) {
  // when FPGA sets data on rising edge:
  // stable with long cables up to 20Mhz
  // short cables up to 32MHz
  gpio = bflb_device_get_by_name("gpio");

  /* spi miso */
  bflb_gpio_init(gpio, SPI_PIN_MISO, GPIO_FUNC_SPI0 | GPIO_ALTERNATE | GPIO_PULLUP | GPIO_SMT_EN | GPIO_DRV_3);
  /* spi mosi */
  bflb_gpio_init(gpio, SPI_PIN_MOSI, GPIO_FUNC_SPI0 | GPIO_ALTERNATE | GPIO_PULLUP | GPIO_SMT_EN | GPIO_DRV_3);
  /* spi clk */
  bflb_gpio_init(gpio, SPI_PIN_SCK, GPIO_FUNC_SPI0 | GPIO_ALTERNATE | GPIO_PULLUP | GPIO_SMT_EN | GPIO_DRV_3);
  /* spi cs */
  bflb_gpio_init(gpio, SPI_PIN_CSN, GPIO_OUTPUT | GPIO_PULLUP | GPIO_SMT_EN | GPIO_DRV_3);
  bflb_gpio_set(gpio, SPI_PIN_CSN);

  struct bflb_spi_config_s spi_cfg = {
    .freq = SPI_FREQUENCY,   // 20MHz
    .role = SPI_ROLE_MASTER,
    .mode = SPI_MODE1,         // mode 1: idle state low, data sampled on falling edge
    .data_width = SPI_DATA_WIDTH_8BIT,
    .bit_order = SPI_BIT_MSB,
    .byte_order = SPI_BYTE_LSB,
    .tx_fifo_threshold = 0,
    .rx_fifo_threshold = 0,
  };
  
  spi_dev = bflb_device_get_by_name("spi0");
  bflb_spi_init(spi_dev, &spi_cfg);

  bflb_spi_feature_control(spi_dev, SPI_CMD_SET_DATA_WIDTH, SPI_DATA_WIDTH_8BIT);

  // display the actual spi frequency
  int freq = bflb_spi_feature_control(spi_dev, SPI_CMD_GET_FREQ, 0);
  debugf("SPI frequency is %d", freq);

  // semaphore to access the spi bus
  spi_sem = xSemaphoreCreateMutex();

  /* interrupt input */
  bflb_irq_disable(gpio->irq_num);
  bflb_gpio_init(gpio, SPI_PIN_IRQ, GPIO_INPUT | GPIO_PULLUP | GPIO_SMT_EN);
  bflb_gpio_int_init(gpio, SPI_PIN_IRQ, GPIO_INT_TRIG_MODE_SYNC_LOW_LEVEL);
  bflb_gpio_irq_attach(SPI_PIN_IRQ, spi_isr);
}

// spi may be used by different threads. Thus begin and end are using
// semaphores

void mcu_hw_spi_begin(void) {
  xSemaphoreTake(spi_sem, 0xffffffffUL); // wait forever
  bflb_gpio_reset(gpio, SPI_PIN_CSN);
}

unsigned char mcu_hw_spi_tx_u08(unsigned char b) {
  return bflb_spi_poll_send(spi_dev, b);
}

void mcu_hw_spi_end(void) {
  bflb_gpio_set(gpio, SPI_PIN_CSN);
  xSemaphoreGive(spi_sem);
}

void mcu_hw_irq_ack(void) {
  // re-enable the interrupt since it was now serviced outside the irq handeler
  bflb_irq_enable(gpio->irq_num);   // resume interrupt processing
}

/* ============================================================================================= */
/* ============================================================================================= */

extern void log_start(void);

extern uint32_t __HeapBase;
extern uint32_t __HeapLimit;

extern uint32_t _heap_wifi_start;
extern uint32_t _heap_wifi_size;

static const uint32_t any_alloc_order[] = {
    MM_HEAP_OCRAM_0,
    MM_HEAP_PSRAM_0,
    MM_HEAP_WRAM_0,
};

extern void bl_show_flashinfo(void);

#define CONSOLE_BAUDRATE 2000000

#if (defined(CONFIG_LUA) || defined(CONFIG_BFLOG) || defined(CONFIG_FATFS))
static struct bflb_device_s *rtc;
#endif

static void ATTR_CLOCK_SECTION __attribute__((noinline)) system_clock_init(void) {
  /* wifipll/audiopll */

#if defined(TANG_MEGA138KPRO) || defined(TANG_PRIMER25K)|| defined(TANG_MEGA60K)
  GLB_Power_On_XTAL_And_PLL_CLK(GLB_XTAL_26M, GLB_PLL_WIFIPLL | GLB_PLL_AUPLL);
#else
  GLB_Power_On_XTAL_And_PLL_CLK(GLB_XTAL_40M, GLB_PLL_WIFIPLL | GLB_PLL_AUPLL);
#endif
  GLB_Set_MCU_System_CLK(GLB_MCU_SYS_CLK_TOP_WIFIPLL_320M);
  HBN_Set_MCU_XCLK_Sel(HBN_MCU_XCLK_XTAL);
  CPU_Set_MTimer_CLK(ENABLE, BL_MTIMER_SOURCE_CLOCK_MCU_XCLK, Clock_System_Clock_Get(BL_SYSTEM_CLOCK_XCLK) / 1000000 - 1);

#ifdef CONFIG_WIFI6
    /* enable wifi clock */
    GLB_PER_Clock_UnGate(GLB_AHB_CLOCK_IP_WIFI_PHY | GLB_AHB_CLOCK_IP_WIFI_MAC_PHY | GLB_AHB_CLOCK_IP_WIFI_PLATFORM);
    GLB_AHB_MCU_Software_Reset(GLB_AHB_MCU_SW_WIFI);
#endif
}

/* TODO: disabled everything we don't need or use */
static void peripheral_clock_init(void) {
  PERIPHERAL_CLOCK_ADC_DAC_ENABLE();
  PERIPHERAL_CLOCK_SEC_ENABLE();
  PERIPHERAL_CLOCK_DMA0_ENABLE();
  PERIPHERAL_CLOCK_UART0_ENABLE();
  PERIPHERAL_CLOCK_UART1_ENABLE();
  PERIPHERAL_CLOCK_SPI0_ENABLE();
  PERIPHERAL_CLOCK_I2C0_ENABLE();
  PERIPHERAL_CLOCK_PWM0_ENABLE();
  PERIPHERAL_CLOCK_TIMER0_1_WDG_ENABLE();
  PERIPHERAL_CLOCK_IR_ENABLE();
  PERIPHERAL_CLOCK_I2S_ENABLE();
  PERIPHERAL_CLOCK_USB_ENABLE();
  PERIPHERAL_CLOCK_CAN_ENABLE();
  PERIPHERAL_CLOCK_AUDIO_ENABLE();
  PERIPHERAL_CLOCK_CKS_ENABLE();
    
  GLB_Set_UART_CLK(ENABLE, HBN_UART_CLK_XCLK, 0);
  GLB_Set_SPI_CLK(ENABLE, GLB_SPI_CLK_MCU_MUXPLL_160M, 0);
  GLB_Set_DBI_CLK(ENABLE, GLB_SPI_CLK_MCU_MUXPLL_160M, 0);
  GLB_Set_I2C_CLK(ENABLE, GLB_I2C_CLK_XCLK, 0);
  GLB_Set_ADC_CLK(ENABLE, GLB_ADC_CLK_XCLK, 1);
  GLB_Set_DIG_CLK_Sel(GLB_DIG_CLK_XCLK);
  GLB_Set_DIG_512K_CLK(ENABLE, ENABLE, 0x4E);
  GLB_Set_PWM1_IO_Sel(GLB_PWM1_IO_SINGLE_END);
  GLB_Set_IR_CLK(ENABLE, GLB_IR_CLK_SRC_XCLK, 19);
  GLB_Set_CAM_CLK(ENABLE, GLB_CAM_CLK_WIFIPLL_96M, 3);
  
  GLB_Set_PKA_CLK_Sel(GLB_PKA_CLK_MCU_MUXPLL_160M);
  
  GLB_Set_USB_CLK_From_WIFIPLL(1);
  GLB_Swap_MCU_SPI_0_MOSI_With_MISO(0);
}

#ifdef CONFIG_CONSOLE_WO
extern void bflb_wo_set_console(struct bflb_device_s *dev);

static void console_init()
{
    struct bflb_device_s *wo;

    wo = bflb_device_get_by_name("wo");
    bflb_wo_uart_init(wo, CONFIG_CONSOLE_UART_BAUDRATE, GPIO_PIN_21);
    bflb_wo_set_console(wo);
}
#else
extern void bflb_uart_set_console(struct bflb_device_s *dev);

static void console_init()
{
  struct bflb_device_s *gpio;
  struct bflb_device_s *uart0;

  gpio = bflb_device_get_by_name("gpio");
  bflb_gpio_uart_init(gpio, PIN_UART_TX, GPIO_UART_FUNC_UART0_TX);
  bflb_gpio_uart_init(gpio, PIN_UART_RX, GPIO_UART_FUNC_UART0_RX);

  struct bflb_uart_config_s cfg;
  cfg.baudrate = CONSOLE_BAUDRATE;
  cfg.data_bits = UART_DATA_BITS_8;
  cfg.stop_bits = UART_STOP_BITS_1;
  cfg.parity = UART_PARITY_NONE;
  cfg.flow_ctrl = 0;
  cfg.tx_fifo_threshold = 7;
  cfg.rx_fifo_threshold = 7;
  cfg.bit_order = UART_LSB_FIRST;
  
  uart0 = bflb_device_get_by_name("uart0");
  
  bflb_uart_init(uart0, &cfg);
  bflb_uart_set_console(uart0);
}
#endif

#ifdef CONFIG_WIFI6
static void wifi_init(void);
#endif

void ram_heap_init(void)
{
    size_t heap_len;

    /* ram heap init */
    if (mem_manager_init() != 0) {
        __builtin_trap();
    }

    /* ocram heap init */
    heap_len = ((size_t)&__HeapLimit - (size_t)&__HeapBase);
    if (mm_register_heap(MM_HEAP_OCRAM_0, "OCRAM", MM_ALLOCATOR_TLSF, &__HeapBase, heap_len) == NULL) {
        debugf("warning: OCRAM heap registration failed (%u bytes)\r\n", (unsigned int)heap_len);
    }
    /* This absolute linker symbol may be zero; retain the runtime check. */
    volatile uintptr_t wram_heap_len = (uintptr_t)&_heap_wifi_size;
    if (wram_heap_len != 0) {
        if (mm_register_heap(MM_HEAP_WRAM_0, "WRAM", MM_ALLOCATOR_TLSF, &_heap_wifi_start, wram_heap_len) == NULL) {
            debugf("warning: WRAM heap registration failed (%u bytes)\r\n", (unsigned int)wram_heap_len);
        }
    }

#ifdef CONFIG_PSRAM
    /* psram init */
    if (board_psram_x8_init() != SUCCESS) {
        puts("psram init fail !!!\r\n");
        __builtin_trap();
    }
#endif

    /* ram info dump */
    debugf("dynamic memory init success\r\n"
           "  ocram heap size: %d Kbyte \r\n",
           ((size_t)&__HeapLimit - (size_t)&__HeapBase) / 1024);

}

enum bflb_rtc_32k_clk_type board_get_rtc_32k_clk_type(void)
{
    return BFLB_RTC_32K_CLK_RC;
}

static int board_flash_init(void)
{
#ifndef CONFIG_BOARD_FLASH_INIT_SKIP
    int ret = bflb_flash_init();
    if (ret != 0) {
        return ret;
    }
#ifndef CONFIG_BOARD_FLASH_LOW_SPEED
    /* Keep Flash setup before switching the system clock. */
    board_set_flash_80m();
#endif
    return ret;
#else
    return 0;
#endif
}

static void sntp_enable_dhcp_servers(void);
static void sntp_start_from_task(void);

static uintptr_t board_irq_flags;
static int board_flash_ret = -1;

static void board_sysinit_flash(const void *arg)
{
    (void)arg;
    board_irq_flags = bflb_irq_save();
    if (board_flash_init() != 0) {
        /* Console and heap are not available yet. Enter the trap handler. */
        __builtin_trap();
    }
}

SYSINIT(board_flash, SI_SUB_HW, SI_ORDER_FIRST, board_sysinit_flash, NULL);

static void board_clock_init(const void *arg)
{
    (void)arg;
    system_clock_init();
    bflb_rtc_init(NULL, board_get_rtc_32k_clk_type());
    peripheral_clock_init();
}

SYSINIT(board_clock, SI_SUB_CLOCK, SI_ORDER_FIRST, board_clock_init, NULL);

static void board_irq_init(const void *arg)
{
    (void)arg;
    bflb_irq_initialize();

#ifdef CONFIG_WIFI6
    extern void interrupt0_handler(void);
    bflb_irq_attach(WIFI_IRQn, (irq_callback)interrupt0_handler, NULL);
    bflb_irq_enable(WIFI_IRQn);
#endif

    gpio = bflb_device_get_by_name("gpio");
    // deinit all GPIOs
    bflb_gpio_deinit(gpio, GPIO_PIN_0);
    bflb_gpio_deinit(gpio, GPIO_PIN_1);
    bflb_gpio_deinit(gpio, GPIO_PIN_2);
    bflb_gpio_deinit(gpio, GPIO_PIN_3);

    bflb_gpio_deinit(gpio, GPIO_PIN_10);
    bflb_gpio_deinit(gpio, GPIO_PIN_11);
    bflb_gpio_deinit(gpio, GPIO_PIN_12);
    bflb_gpio_deinit(gpio, GPIO_PIN_13);
    bflb_gpio_deinit(gpio, GPIO_PIN_14);
    bflb_gpio_deinit(gpio, GPIO_PIN_15);
    bflb_gpio_deinit(gpio, GPIO_PIN_16);
    bflb_gpio_deinit(gpio, GPIO_PIN_17);

    bflb_gpio_deinit(gpio, GPIO_PIN_20);
    bflb_gpio_deinit(gpio, GPIO_PIN_21);
    bflb_gpio_deinit(gpio, GPIO_PIN_22);

    bflb_gpio_deinit(gpio, GPIO_PIN_27);
    bflb_gpio_deinit(gpio, GPIO_PIN_28);
    bflb_gpio_deinit(gpio, GPIO_PIN_29);
    bflb_gpio_deinit(gpio, GPIO_PIN_30);

}

SYSINIT(board_irq, SI_SUB_INTR, SI_ORDER_FIRST, board_irq_init, NULL);

static void board_console_init(const void *arg)
{
    (void)arg;
#ifndef CONFIG_BSP_CONSOLE_USB_CDC
    console_init();
#endif
}

SYSINIT(board_console, SI_SUB_DRIVERS, SI_ORDER_FIRST, board_console_init, NULL);

static void board_heap_init(const void *arg)
{
    (void)arg;
    ram_heap_init();
#if defined(CONFIG_PSRAM) || defined(CONFIG_PSRAM_XIP)
    ram_psram_heap_init();
#endif
    if (mm_heap_set_any_alloc_order(any_alloc_order, sizeof(any_alloc_order) / sizeof(any_alloc_order[0])) != 0) {
        __builtin_trap();
    }
    if (kfree_size(0) == 0) {
        puts("heap init failed: no usable memory\r\n");
        __builtin_trap();
    }
}

SYSINIT(board_heap, SI_SUB_DRIVERS, SI_ORDER_SECOND, board_heap_init, NULL);

void bl_show_log(void)
{
    puts("\r\n");
    puts("  ____               __  __      _       _       _     \r\n");
    puts(" |  _ \\             / _|/ _|    | |     | |     | |    \r\n");
    puts(" | |_) | ___  _   _| |_| |_ __ _| | ___ | | __ _| |__  \r\n");
    puts(" |  _ < / _ \\| | | |  _|  _/ _` | |/ _ \\| |/ _` | '_ \\ \r\n");
    puts(" | |_) | (_) | |_| | | | || (_| | | (_) | | (_| | |_) |\r\n");
    puts(" |____/ \\___/ \\__,_|_| |_| \\__,_|_|\\___/|_|\\__,_|_.__/ \r\n");
    puts("\r\n");
    puts("Build:" BFLB_BUILD_TIME ", " BFLB_BUILD_DATE "\r\n");
    puts("Copyright (c) 2022 Bouffalolab team\r\n");
}

const char *bl_sys_version(const char ***ctx)
{
    extern uint8_t _version_info_section_start;
    extern uint8_t _version_info_section_end;
    const char **const version_section_start = (const char **)&_version_info_section_start;
    const char **const version_section_end = (const char **)&_version_info_section_end;
    const char *version_str;

    //init
    if (NULL == (*ctx)) {
        (*ctx) = version_section_start;
    }
    //check the end
    if (version_section_end == (*ctx)) {
        return NULL;
    }
    version_str = (**ctx);
    *ctx = (*ctx) + 1;
    return version_str;
}

void bl_show_component_version(void)
{
    const char *version_str;
    const char **ctx = NULL;
    bflb_verinf_t version = { 0 };

    puts("Version of used components:\r\n");
    while ((version_str = bl_sys_version(&ctx))) {
        puts("\tVersion: ");
        puts(version_str);
        puts("\r\n");
    }

    if (bflb_sf_ctrl_get_flash_image_offset(0, 0) <= 0x2000) {
        puts("\tBoot2 maybe not exist!\r\n");
    } else {
        puts("\tVersion: ");
        bflb_get_boot2_info_from_flash(&version);
        printf("component_version_boot2: %d.%d.%d\r\n", version.x, version.y, version.z);
    }
}

void bl_show_chipinfo(void)
{
    bflb_efuse_device_info_type device_info;
    bflb_efuse_get_device_info(&device_info);

    printf("======== chip info ========\r\n");
    printf("package          %s\r\n", device_info.package_name);
    printf("flash_info       %s\r\n", device_info.flash_info_name);
    printf("psram_info       %s\r\n", device_info.psram_info_name);
    printf("version          A%d\r\n", device_info.version);
}

static void board_services_init(const void *arg)
{
    uint32_t xtal_value = 0;
    (void)arg;

    bl_show_log();
    bl_show_component_version();
    bl_show_chipinfo();
    bl_show_flashinfo();

    debugf("uart  sig1:%08x, sig2:%08x\r\n", getreg32(GLB_BASE + GLB_UART_CFG1_OFFSET), getreg32(GLB_BASE + GLB_UART_CFG2_OFFSET));
    debugf("clock gen1:%08x, gen2:%08x\r\n", getreg32(GLB_BASE + GLB_CGEN_CFG1_OFFSET), getreg32(GLB_BASE + GLB_CGEN_CFG2_OFFSET));
    HBN_Get_Xtal_Value(&xtal_value);
    debugf("xtal:%dHz(%s)\r\n", xtal_value, ((getreg32(AON_BASE + AON_XTAL_CFG_OFFSET) >> 3) & 0x01) ? "oscillator" : "crystal");


    log_start();
#if (defined(CONFIG_LUA) || defined(CONFIG_BFLB_LOG) || defined(CONFIG_FATFS))
    rtc = bflb_device_get_by_name("rtc");
#endif
    bflb_sec_mutex_init();
}

SYSINIT(board_services, SI_SUB_DRIVERS, SI_ORDER_THIRD, board_services_init, NULL);

static void board_console_finish(void)
{
#ifdef CONFIG_BSP_CONSOLE_USB_CDC
    usb_console_init();
#endif
#if !defined(CONFIG_BOARD_FLASH_INIT_SKIP) && !defined(CONFIG_BOARD_FLASH_LOW_SPEED)
    uint32_t flash_clock = bflb_clk_get_peripheral_clock(BFLB_DEVICE_TYPE_FLASH, 0);
    if (flash_clock < 80000000U) {
        debugf("\033[1;31m[WARN] Flash clock did not reach 80 MHz (configured: %u MHz)\033[0m\r\n",
               (unsigned int)(flash_clock / 1000000U));
    }
#endif
    debugf("board init done\r\n");
    debugf("===========================\r\n");
}

static void board_sysinit_finish(const void *arg) {
    (void)arg;
    /* unlock */
    bflb_irq_restore(board_irq_flags);

    debugf("board init done");
    debugf("===========================");
}

SYSINIT(board_finish, SI_SUB_DRIVERS, SI_ORDER_FOURTH, board_sysinit_finish, NULL);

#if defined(MINI20K_BL618) && defined(ENABLE_ROCKER)
static const uint8_t rocker_pin[] = { PIN_ROCKER_CLICK, PIN_ROCKER_UP, PIN_ROCKER_DOWN };
static uint8_t rocker_previous_pressed;
static int rocker_active = -1;
static bool rocker_reported;
static TickType_t rocker_check_time;

static void rocker_timer_handler(TimerHandle_t timer) {
  uint8_t pressed = 0;
  TickType_t now = xTaskGetTickCount();
  (void)timer;

  for (int i = 0; i < 3; i++) {
    if (!bflb_gpio_read(gpio, rocker_pin[i]))
      pressed |= (uint8_t)(1u << i);
    if ((pressed & (1u << i)) && !(rocker_previous_pressed & (1u << i))) {
      rocker_active = i;
      rocker_reported = false;
      rocker_check_time = now;
    }
  }
  rocker_previous_pressed = pressed;

  if (rocker_active < 0 ||
      now - rocker_check_time < pdMS_TO_TICKS(rocker_reported ? 100 : 10))
    return;

  if (!(pressed & (1u << rocker_active))) {
    menu_notify(MENU_EVENT_KEY_RELEASE);
    rocker_active = -1;
  } else {
    if (!rocker_reported) {
      if (rocker_active == 0) {
        menu_notify(osd_is_visible() ? MENU_EVENT_SELECT : MENU_EVENT_ROCKER);
      } else {
        bool swap = inifile_config_get_int("menu", "rocker", 0) != 0;
        menu_notify((rocker_active == 1) != swap ? MENU_EVENT_UP : MENU_EVENT_DOWN);
      }
      rocker_reported = true;
    }
    rocker_check_time = now;
  }
}

static void rocker_init(void) {
  debugf("Initializing ROCKER");
  for (int i = 0; i < 3; i++) {
    bflb_gpio_init(gpio, rocker_pin[i], GPIO_INPUT | GPIO_PULLUP | GPIO_SMT_EN);
    if (!bflb_gpio_read(gpio, rocker_pin[i]))
      rocker_previous_pressed |= (uint8_t)(1u << i);
  }

  /* Poll rather than sharing the FPGA SPI interrupt's GPIO IRQ. */
  TimerHandle_t timer = xTimerCreate("Rocker timer", pdMS_TO_TICKS(10), pdTRUE,
                                     NULL, rocker_timer_handler);
  if (timer == NULL || xTimerStart(timer, 0) != pdPASS) {
    debugf("Failed to start ROCKER timer");
    abort();
  }
}
#endif

#if IS_ENABLED(CONFIG_COMPAT_V2)
void board_init(void)
{
    debugf("[W] deprecated: %s() is handled by SYSINIT, will be removed in Bouffalo SDK v3\r\n", __func__);
}

#endif /* IS_ENABLED(CONFIG_COMPAT_V2) */

static struct bflb_device_s *uart0;

void mcu_hw_init(void) {
  debugf("\r\n\r\n" LOGO "        FPGA Companion for BL616\r\n\r\n");

  gpio = bflb_device_get_by_name("gpio");

#if defined(M0S_DOCK)
  // init on-board LEDs
  bflb_gpio_init(gpio, PIN_LED, GPIO_OUTPUT | GPIO_PULLUP | GPIO_SMT_EN | GPIO_DRV_0);
  bflb_gpio_init(gpio, GPIO_PIN_28, GPIO_OUTPUT | GPIO_PULLUP | GPIO_SMT_EN | GPIO_DRV_0);
  // both leds off
  bflb_gpio_reset(gpio, PIN_LED);
  bflb_gpio_reset(gpio, GPIO_PIN_28);
#ifdef PIN_nCFG 
  // configure FPGA nRECONFIG to input as bidirectional pin
  bflb_gpio_init(gpio, PIN_nCFG, GPIO_INPUT | GPIO_PULLUP | GPIO_SMT_EN);
#endif
#elif defined(TANG_NANO20K)|| defined(TANG_NANO20K_V3923)
  /* */
#elif defined(TANG_MEGA138KPRO)
  /* LED6 enable */
  bflb_gpio_init(gpio, GPIO_PIN_20, GPIO_OUTPUT | GPIO_FLOAT | GPIO_SMT_EN | GPIO_DRV_3);
  bflb_gpio_reset(gpio, GPIO_PIN_20);
  /* configure JTAGSEL */
  bflb_gpio_init(gpio, PIN_JTAGSEL, GPIO_OUTPUT | GPIO_PULLUP | GPIO_SMT_EN | GPIO_DRV_3);
  bflb_gpio_reset(gpio, PIN_JTAGSEL);
#elif defined(TANG_PRIMER25K)
  /* LED5 enable 
  bflb_gpio_init(gpio, GPIO_PIN_20, GPIO_OUTPUT | GPIO_FLOAT | GPIO_SMT_EN | GPIO_DRV_3);
  bflb_gpio_reset(gpio, GPIO_PIN_20);
  */
  /* configure JTAGSEL_n */
  bflb_gpio_init(gpio, PIN_JTAGSEL, GPIO_OUTPUT | GPIO_PULLUP | GPIO_SMT_EN | GPIO_DRV_3);
  bflb_gpio_reset(gpio, PIN_JTAGSEL);
#elif defined(TANG_CONSOLE60K)
  /* configure JTAGSEL_n */
  bflb_gpio_init(gpio, PIN_JTAGSEL, GPIO_OUTPUT | GPIO_PULLUP | GPIO_SMT_EN | GPIO_DRV_3);
  bflb_gpio_reset(gpio, PIN_JTAGSEL);
  /* configure PIN_TF_SDIO_SEL to FPGA */
  bflb_gpio_init(gpio, PIN_TF_SDIO_SEL, GPIO_OUTPUT | GPIO_FLOAT | GPIO_SMT_EN | GPIO_DRV_3);
  bflb_gpio_reset(gpio, PIN_TF_SDIO_SEL);
#elif defined(TANG_MEGA60K)
  /* configure JTAGSEL_n */
  bflb_gpio_init(gpio, PIN_JTAGSEL, GPIO_OUTPUT | GPIO_PULLUP | GPIO_SMT_EN | GPIO_DRV_3);
  bflb_gpio_reset(gpio, PIN_JTAGSEL);
#elif defined(MINI20K_BL618)
  // init on-board LED
  bflb_gpio_init(gpio, PIN_LED, GPIO_OUTPUT | GPIO_PULLUP | GPIO_SMT_EN | GPIO_DRV_0);
  bflb_gpio_reset(gpio, PIN_LED);
  /* configure USB multiplex for MINI20K_BL618 facing USB-C connector*/
  bflb_gpio_init(gpio, PIN_USBSEL, GPIO_OUTPUT | GPIO_PULLUP | GPIO_SMT_EN | GPIO_DRV_3);
  bflb_gpio_set(gpio, PIN_USBSEL);
  // configure FPGA nRECONFIG to input as bidirectional pin
  bflb_gpio_init(gpio, PIN_nCFG, GPIO_INPUT | GPIO_PULLUP | GPIO_SMT_EN);
#endif
  mcu_hw_spi_init();

#if defined(MINI20K_BL618) && defined(ENABLE_ROCKER)
  rocker_init();
#endif

  uart0 = bflb_device_get_by_name("uart0");
  shell_init_with_task(uart0);

// support JTAG programming via USB-C
#if defined(M0S_DOCK) || defined(MINI20K_BL618)
  usb_jtag_programmer();
#endif

#ifdef CONFIG_WIFI6
  wifi_init();
#endif

#ifdef ENABLE_JTAG
  mcu_hw_jtag_init();
#endif
  usb_host();

}

void stop_hid(void) {
  struct usb_config *usb = &usb_config;

  for (int i = 0; i < CONFIG_USBHOST_MAX_HID_CLASS; i++) {
    if(usb->hid_info[i].state != STATE_NONE ) {
      usb_debugf("HID shutdown %d", i);
      usb->hid_info[i].stop = 1;
    }
  }

  for (int i = 0; i < CONFIG_USBHOST_MAX_XBOX_CLASS; i++) {
    if(usb->xbox_info[i].state != STATE_NONE ) {
      usb_debugf("HID xbox shutdown %d", i);
      usb->xbox_info[i].stop = 1;
    }
  }
 }

extern void bl_sys_reset_system(void);

void mcu_hw_reset(void) {
  debugf("HW reset");

  struct bflb_device_s *wdg;
  struct bflb_wdg_config_s wdg_cfg;
  wdg_cfg.clock_source = WDG_CLKSRC_32K;
  wdg_cfg.clock_div = 31;
  wdg_cfg.comp_val = 1500;
  wdg_cfg.mode = WDG_MODE_RESET;

  wdg = bflb_device_get_by_name("watchdog0");
  bflb_wdg_stop(wdg);
  bflb_wdg_init(wdg, &wdg_cfg);
#ifndef TANG_PRIMER25K 
  bflb_wdg_start(wdg);
#endif

  stop_hid();
  bflb_mtimer_delay_ms(500);

  gpio = bflb_device_get_by_name("gpio");
  bflb_irq_disable(gpio->irq_num);

  bflb_gpio_deinit(gpio, GPIO_PIN_2); // BL616 CHIP_EN

  usbh_deinitialize(0);

  bflb_mtimer_delay_ms(20);

  HBN_Set_User_Boot_Config(0); //HAL_REBOOT_AS_BOOTPIN
  debugf("deinit done and waiting for WDT POR reset");
#ifdef TANG_PRIMER25K
  bl_sys_reset_system();
#endif

  while (1) {
    /*empty dead loop*/
  }
}

void mcu_hw_port_byte(unsigned char byte) {
  debugf("port byte %d", byte);
}

#ifdef CONFIG_WIFI6
extern int wifi_mgmr_sta_scanlist(void);
#endif

// the network connection state
#define NETWORK_STATUS_UNINITIALIZED        (0)
#define NETWORK_STATUS_TCPIP_INIT         (1<<0) // lwip has been initialized
#define NETWORK_STATUS_WIFI               (1<<1) // current setup is wifi based
#define NETWORK_STATUS_UP                 (1<<2) // wifi connected or ethernet up
#define NETWORK_STATUS_HAS_ADDR           (1<<3) // IP address is valid
#define NETWORK_STATUS_SNTP_STARTED       (1<<4) // sntp app is running
#define NETWORK_STATUS_TCP_CONNECTED      (1<<5) // the at wifi tcp connection is established
#define NETWORK_STATUS_WIFI_AUTO          (1<<6) // WiFi started from config file (no serial AT-WiFi IO)
#define USB_ETH_RX_TASK_STACK_SIZE         1024
#define NETWORK_LINK_TASK_STACK_SIZE       512

static uint8_t network_status = NETWORK_STATUS_UNINITIALIZED;

enum network_interface {
  NETWORK_INTERFACE_NONE,
  NETWORK_INTERFACE_WIFI,
  NETWORK_INTERFACE_RTL8152,
  NETWORK_INTERFACE_ASIX
};

static enum network_interface active_network_interface = NETWORK_INTERFACE_NONE;
static enum network_interface active_usb_network_interface = NETWORK_INTERFACE_NONE;
static struct netif *active_network_netif = NULL;
static struct usbh_rtl8152 *active_rtl8152 = NULL;
static struct usbh_asix *active_asix = NULL;
static TaskHandle_t network_link_task = NULL;
static TimerHandle_t dhcp_handle = NULL;

static bool network_uses_dhcp(void)
{
  return inifile_config_get_int("network", "mode", 1) == 1;
}

static void network_get_static_ipv4(ip4_addr_t *ipaddr, ip4_addr_t *netmask,
                                    ip4_addr_t *gateway)
{
  ip4_addr_set_u32(ipaddr,
                   htonl(inifile_config_get_ip("network", "ip", 0xc0a80002)));
  ip4_addr_set_u32(netmask,
                   htonl(inifile_config_get_ip("network", "mask", 0xffffff00)));
  ip4_addr_set_u32(gateway,
                   htonl(inifile_config_get_ip("network", "gw", 0xc0a80001)));
}

static void network_set_static_dns_callback(void *arg)
{
  (void)arg;

  ip_addr_t dns;
  ip_addr_set_ip4_u32(&dns,
                      htonl(inifile_config_get_ip("network", "dns", 0)));
  dns_setserver(0, &dns);
}

static void network_apply_static_dns(void)
{
  if (!inifile_config_has("network", "dns"))
    return;

  if (tcpip_callback_with_block(network_set_static_dns_callback, NULL, 1) !=
      ERR_OK)
    debugf("Failed to apply static DNS configuration");
}

static void network_apply_static_ipv4(struct netif *netif)
{
  ip4_addr_t ipaddr, netmask, gateway;
  network_get_static_ipv4(&ipaddr, &netmask, &gateway);
  if (netifapi_netif_set_addr(netif, &ipaddr, &netmask, &gateway) != ERR_OK) {
    debugf("Failed to apply static network configuration");
    return;
  }

  network_apply_static_dns();

  if (!(network_status & NETWORK_STATUS_HAS_ADDR))
    menu_notify_ip(ip4addr_ntoa(&ipaddr));
  network_status |= NETWORK_STATUS_HAS_ADDR;
}

#define SNTP_FALLBACK_SERVER "pool.ntp.org"

static void sntp_configure_servers(void)
{
  bool has_configured_servers = inifile_config_has("ntp", "ip");

  if (has_configured_servers) {
    for (int i = 0; i < inifile_config_num_values("ntp", "ip"); i++) {
      ip_addr_t server;
      ip_addr_set_ip4_u32(&server,
                          htonl(inifile_config_get_ip_n("ntp", "ip", 0, i)));
      sntp_setserver(i, &server);
    }
  }

  sntp_servermode_dhcp(!has_configured_servers);
}

static void sntp_enable_dhcp_servers_callback(void *arg)
{
  (void)arg;
  sntp_configure_servers();
}

static void sntp_enable_dhcp_servers(void)
{
  tcpip_callback_with_block(sntp_enable_dhcp_servers_callback, NULL, 1);
}

static void sntp_start_callback(void *arg)
{
  (void)arg;
  if (!(network_status & NETWORK_STATUS_SNTP_STARTED)) {
    network_status |= NETWORK_STATUS_SNTP_STARTED;
    sntp_configure_servers();
#if SNTP_SERVER_DNS
    if (ip_addr_isany(sntp_getserver(0)) && sntp_getservername(0) == NULL)
      sntp_setservername(0, SNTP_FALLBACK_SERVER);
#endif
    sntp_init();
  }
}

static void sntp_start_from_task(void)
{
  tcpip_callback_with_block(sntp_start_callback, NULL, 0);
}

uint8_t mcu_hw_network_status(void)
{
  return network_status;
}

#define WIFI_STACK_SIZE  (1536)
#define TASK_PRIORITY_FW (16)

// the wifi connection state
#define WIFI_STATE_UNKNOWN      0
#define WIFI_STATE_DISCONNECTED 1
#define WIFI_STATE_CONNECTING   2
#define WIFI_STATE_CONNECTED    3

static int wifi_state = WIFI_STATE_UNKNOWN;

#ifdef CONFIG_WIFI6
static volatile bool wifi_manager_ready = false;
static volatile bool wifi_auto_connect_pending = false;
static bool wifi_auto_connect_started = false;

static bool wifi_reconnect_enabled = false;
static QueueHandle_t wifi_event_queue = NULL;
static uint32_t wifi_reported_ip = 0;
static void wifi_auto_connect_start_if_ready(void);

static void wifi_auto_connect_task(void *param)
{
  (void)param;
  char *ssid = inifile_config_get_str("wifi", "ssid");
  char *key = inifile_config_get_str("wifi", "pass");

  if (!ssid || !key) {
    debugf("No WiFi setup");
    network_status &= ~NETWORK_STATUS_WIFI_AUTO;
    wifi_auto_connect_started = false;
    vTaskDelete(NULL);
    return;
  }

  network_status |= NETWORK_STATUS_WIFI_AUTO;
  debugf("Connecting to WiFi '%s'", ssid);
  if (!mcu_hw_wifi_connect(ssid, key)) {
    if (wifi_reconnect_enabled) {
      debugf("WiFi connection pending; SDK will retry in background");
    } else {
      debugf("WiFi auto-connect failed");
      network_status &= ~NETWORK_STATUS_WIFI_AUTO;
      wifi_auto_connect_started = false;
      wifi_auto_connect_start_if_ready();
    }
  }
  vTaskDelete(NULL);
}

static void wifi_auto_connect_start_if_ready(void)
{
  if (!wifi_auto_connect_pending || !wifi_manager_ready ||
      wifi_auto_connect_started)
    return;
  if (active_network_interface == NETWORK_INTERFACE_RTL8152 ||
      active_network_interface == NETWORK_INTERFACE_ASIX)
    return;

  wifi_auto_connect_pending = false;
  wifi_auto_connect_started = true;
  if (xTaskCreate(wifi_auto_connect_task, "wifi auto", 1024, NULL,
                  TASK_PRIORITY_FW, NULL) != pdPASS) {
    wifi_auto_connect_started = false;
    network_status &= ~NETWORK_STATUS_WIFI_AUTO;
    debugf("Failed to start WiFi auto-connect task");
  }
}

static int wifi_connect_with_network_config(const char *ssid, const char *key)
{
  wifi_mgmr_sta_connect_params_t params = {0};
  size_t ssid_len = strlen(ssid);
  size_t key_len = strlen(key);

  if (ssid_len > sizeof(params.ssid) || key_len > sizeof(params.key)) {
    debugf("WiFi credentials exceed supported length");
    return -1;
  }

  memcpy(params.ssid, ssid, ssid_len);
  memcpy(params.key, key, key_len);
  params.ssid_len = (uint8_t)ssid_len;
  params.key_len = (uint8_t)key_len;
  params.use_dhcp = network_uses_dhcp();
  params.quick_connect = 1;

  const wifi_mgmr_sta_reconnect_policy_t policy = {
    .mode = WIFI_MGMR_STA_RECONNECT_MODE_EXP_BACKOFF,
    .auth_fail_threshold = WIFI_MGMR_STA_RECONNECT_DEFAULT_AUTH_FAIL_THRESHOLD,
    .fixed_interval_sec = WIFI_MGMR_STA_RECONNECT_DEFAULT_FIXED_INTERVAL_SEC,
  };
  if (wifi_mgmr_sta_reconnect_policy_set(&policy) != 0) {
    debugf("Failed to configure WiFi reconnect policy");
    return -1;
  }
  if (wifi_mgmr_sta_autoconnect_enable() != 0) {
    debugf("Failed to enable WiFi automatic reconnection");
    return -1;
  }

  int ret = wifi_mgmr_sta_connect(&params);
  if (ret != 0) {
    if (wifi_mgmr_sta_autoconnect_disable() != 0)
      debugf("Failed to disable WiFi automatic reconnection");
    wifi_reconnect_enabled = false;
    return ret;
  }
  wifi_reconnect_enabled = true;
  return 0;
}

void mcu_hw_wifi_auto_connect(void)
{
  if (!inifile_config_has("wifi", "ssid") ||
      !inifile_config_has("wifi", "pass")) {
    debugf("No WiFi setup");
    return;
  }

  wifi_auto_connect_pending = true;
  wifi_auto_connect_start_if_ready();
}

static void wifi_got_ip(const ip4_addr_t *ip, bool force_notify)
{
  if (active_network_interface != NETWORK_INTERFACE_NONE &&
      active_network_interface != NETWORK_INTERFACE_WIFI) {
    debugf("WiFi: got IP ignored; active interface is %d",
           active_network_interface);
    return;
  }

  active_network_interface = NETWORK_INTERFACE_WIFI;
  if (force_notify || wifi_reported_ip != ip->addr) {
    const char *ipaddr = ip4addr_ntoa(ip);
    debugf("WiFi: got IP %s, notifying OSD", ipaddr);
    menu_notify_ip(ipaddr);
    wifi_reported_ip = ip->addr;
  }
  network_status |= NETWORK_STATUS_WIFI | NETWORK_STATUS_UP | NETWORK_STATUS_HAS_ADDR;
  sntp_start_from_task();
}

static void wifi_lost_ip(void)
{
  if (active_network_interface != NETWORK_INTERFACE_WIFI)
    return;

  active_network_interface = NETWORK_INTERFACE_NONE;
  wifi_reported_ip = 0;
  network_status &= ~(NETWORK_STATUS_UP | NETWORK_STATUS_HAS_ADDR |
                      NETWORK_STATUS_TCP_CONNECTED);
  menu_notify_network_disconnected();
}

static void wifi_suspend_reconnect(void)
{
  if (!wifi_reconnect_enabled)
    return;

  if (wifi_mgmr_sta_autoconnect_disable() != 0) {
    debugf("Failed to suspend WiFi automatic reconnection");
    return;
  }
  wifi_reconnect_enabled = false;
  wifi_auto_connect_started = false;
  if (wifi_sta_disconnect() != 0)
    debugf("Failed to disconnect WiFi while USB Ethernet is active");
}

static void wifi_ip_monitor(void *arg)
{
  (void)arg;

  for (;;) {
    if (active_network_interface == NETWORK_INTERFACE_RTL8152 ||
        active_network_interface == NETWORK_INTERFACE_ASIX) {
      wifi_suspend_reconnect();
    } else {
      ip4_addr_t ip, gw, mask, dns;
      wifi_sta_ip4_addr_get(&ip.addr, &mask.addr, &gw.addr, &dns.addr);
      if (wifi_mgmr_sta_state_get() != 1 || ip4_addr_isany_val(ip)) {
        wifi_lost_ip();
      } else {
        wifi_got_ip(&ip, false);
      }
    }
    vTaskDelay(pdMS_TO_TICKS(500));
  }
}

void wifi_event_handler(async_input_event_t ev, void *priv)
{
  uint32_t code = ev->code;

  switch (code) {
  case CODE_WIFI_ON_INIT_DONE: {
    debugf("[APP] [EVT] %s, CODE_WIFI_ON_INIT_DONE", __func__);
    wifi_mgmr_scan_filter_hidden_ssid(0);
  } break;
  case CODE_WIFI_ON_MGMR_DONE: {
    debugf("[APP] [EVT] %s, CODE_WIFI_ON_MGMR_DONE", __func__);
    wifi_manager_ready = true;
    wifi_auto_connect_start_if_ready();
  } break;
  case CODE_WIFI_ON_SCAN_DONE: {
    debugf("[APP] [EVT] %s, CODE_WIFI_ON_SCAN_DONE", __func__);
    wifi_mgmr_sta_scanlist();
    unsigned char evt = 1; 
    xQueueSendFromISR(wifi_event_queue, &evt, 0);
  } break;
  case CODE_WIFI_ON_CONNECTED: {
    debugf("[APP] [EVT] %s, CODE_WIFI_ON_CONNECTED", __func__);
    if (active_network_interface != NETWORK_INTERFACE_NONE &&
        active_network_interface != NETWORK_INTERFACE_WIFI) {
      break;
    }
    /*
     * Do not mark WiFi as the active interface on plain association.
     * A WiFi link without an IP address should not block USB Ethernet,
     * which may already be up and have a valid IPv4 lease.
     */
    network_status |= NETWORK_STATUS_WIFI;
    bool static_ip_applied = false;
    if (!network_uses_dhcp()) {
      ip4_addr_t ipaddr, netmask, gateway;
      network_get_static_ipv4(&ipaddr, &netmask, &gateway);
      if (wifi_mgmr_sta_ip_set(ipaddr.addr, netmask.addr, gateway.addr, 0) == 0) {
        network_apply_static_dns();
        wifi_got_ip(&ipaddr, true);
        static_ip_applied = true;
      } else {
        debugf("Failed to apply static WiFi network configuration");
      }
    }
    unsigned char evt = 3; 
    xQueueSendFromISR(wifi_event_queue, &evt, 0);
    if (static_ip_applied) {
      unsigned char static_ip_evt = 4;
      xQueueSendFromISR(wifi_event_queue, &static_ip_evt, 0);
    }
  } break;
  case CODE_WIFI_ON_GOT_IP: {
    debugf("[APP] [EVT] %s, CODE_WIFI_ON_GOT_IP", __func__);
    ip4_addr_t ip, gw, mask, dns;
    wifi_sta_ip4_addr_get(&ip.addr, &mask.addr, &gw.addr, &dns.addr);
    wifi_got_ip(&ip, true);
    unsigned char evt = 4; 
    xQueueSendFromISR(wifi_event_queue, &evt, 0);
  } break;
  case CODE_WIFI_ON_DISCONNECT: {
    debugf("[APP] [EVT] %s, CODE_WIFI_ON_DISCONNECT", __func__);
    wifi_lost_ip();
    if (wifi_reconnect_enabled)
      debugf("WiFi disconnected; SDK will retry in background");
  } break;
  case CODE_WIFI_ON_SCAN_DONE_CONNECTING: {
    debugf("[APP] [EVT] %s, CODE_WIFI_ON_SCAN_DONE_CONNECTING", __func__);
  } break;
  case CODE_WIFI_ON_AP_STARTED: {
    debugf("[APP] [EVT] %s, CODE_WIFI_ON_AP_STARTED", __func__);
  } break;
  case CODE_WIFI_ON_AP_STOPPED: {
    debugf("[APP] [EVT] %s, CODE_WIFI_ON_AP_STOPPED", __func__);
  } break;
  case CODE_WIFI_ON_AP_STA_ADD: {
    debugf("[APP] [EVT] [AP] [ADD] %lld", xTaskGetTickCount());
  } break;
  case CODE_WIFI_ON_AP_STA_DEL: {
    debugf("[APP] [EVT] [AP] [DEL] %lld", xTaskGetTickCount());
  } break;
  default:
    debugf("[APP] [EVT] Unknown code %u ", code);
  }
}

void wifi_start_firmware_task(void *param)
{
    network_status |= NETWORK_STATUS_TCPIP_INIT | NETWORK_STATUS_WIFI;
    debugf("Starting wifi ...");

    sntp_enable_dhcp_servers();

    vTaskDelete(NULL);
}


static void wifi_init(void) {
  wifi_event_queue = xQueueCreate(10, sizeof(char));

  async_register_event_filter(EV_WIFI, wifi_event_handler, NULL);

  xTaskCreate(wifi_start_firmware_task, "wifi init", 1024, NULL, 10, NULL);
  xTaskCreate(wifi_ip_monitor, "wifi ip", 1024, NULL, 10, NULL);
}

static void wait4event(char code) {
  TickType_t start = xTaskGetTickCount();
  while (xTaskGetTickCount() - start < pdMS_TO_TICKS(30000)) {
    if (code == 4 &&
        (active_network_interface == NETWORK_INTERFACE_RTL8152 ||
         active_network_interface == NETWORK_INTERFACE_ASIX))
      return;

    /* IP state also covers a recovery whose notification was already consumed. */
    if (code == 4 && active_network_interface == NETWORK_INTERFACE_WIFI &&
        wifi_reported_ip != 0 && wifi_mgmr_sta_state_get() == 1)
      return;

    char evt;
    if (xQueueReceive(wifi_event_queue, &evt, pdMS_TO_TICKS(100))) {
      debugf("event: %d", evt);
      if (evt == code && code != 4)
        return;
    }
  }
}

static const char *auth_mode_str(int authmode) {
  static const struct { int mode; char *str; } mode_str[] = {
    { WIFI_EVENT_BEACON_IND_AUTH_OPEN, "OPEN" },
    { WIFI_EVENT_BEACON_IND_AUTH_WEP, "WEP" },
    { WIFI_EVENT_BEACON_IND_AUTH_WPA_PSK, "WPA-PSK" },
    { WIFI_EVENT_BEACON_IND_AUTH_WPA2_PSK,"WPA2-PSK" },
    { WIFI_EVENT_BEACON_IND_AUTH_WPA_WPA2_PSK, "WPA-WPA2-PSK" },
    { WIFI_EVENT_BEACON_IND_AUTH_WPA_ENT, "ENTERPRISE" },
    { WIFI_EVENT_BEACON_IND_AUTH_WPA3_SAE, "WPA3-SAE" },
    { WIFI_EVENT_BEACON_IND_AUTH_WPA2_PSK_WPA3_SAE, "WPA2-PSK-WPA3-SAE" },
    { -1, "<unknown>" }
  };

  int i;
  for(i=0;mode_str[i].mode != -1;i++)
    if(mode_str[i].mode == authmode)
      return mode_str[i].str;

  return mode_str[i].str;
}

static void wifi_scan_item_cb(void *env, void *arg, wifi_mgmr_scan_item_t *item) {
  debugf("scan item cb %s", item->ssid);

  char str[74];
  snprintf(str, sizeof(str), "SSID %s, RSSI %d, CH %d, %s\r\n", item->ssid, item->rssi,
	   item->channel, auth_mode_str(item->auth));

  at_wifi_puts(str);
}  

void mcu_hw_wifi_scan(void) {
  if (!(network_status & NETWORK_STATUS_TCPIP_INIT) ||
      !(network_status & NETWORK_STATUS_WIFI)) {
    if (!(network_status & NETWORK_STATUS_TCPIP_INIT)) {
      debugf("Ignoring WiFi command since TCP stack is not initialized");
      at_wifi_puts("TCPIP not available\r\n");
    } else {
      debugf("Ignoring WiFi command since network hardware is not WiFi");
      at_wifi_puts("WiFi not available\r\n");
    }
    return;
  }

  debugf("WiFi: Performing scan");

  static wifi_mgmr_scan_params_t config;
  memset(&config, 0, sizeof(wifi_mgmr_scan_params_t));

  /* time per channel in TUs (1 TU = 1024 us), ~220 ms */
  config.duration = 215;

  if (0 != wifi_mgmr_sta_scan(&config)) {
    at_wifi_puts("Scan failed\r\n");
    return;
  }

  at_wifi_puts("Scanning...\r\n"); 
  wait4event(1);

  if (0 != wifi_mgmr_scan_ap_all(NULL, NULL, wifi_scan_item_cb)) {
    at_wifi_puts("Scan all failed\r\n");
  };
}

static void wifi_info()
{
    ip4_addr_t ip, gw, mask, dns;
    char str[64];
    char str_tmp[20];

    wifi_sta_ip4_addr_get(&ip.addr, &mask.addr, &gw.addr, &dns.addr);

    ip4addr_ntoa_r((ip4_addr_t *) &ip.addr, str_tmp, sizeof(str_tmp));
    debugf("IP  :%s", str_tmp);
    snprintf(str, sizeof(str), "IP  :%s \r\n", str_tmp);
    at_wifi_puts(str);

    ip4addr_ntoa_r((ip4_addr_t *) &mask.addr, str_tmp, sizeof(str_tmp));
    debugf("MASK:%s", str_tmp);
    snprintf(str, sizeof(str), "MASK:%s \r\n", str_tmp);
    at_wifi_puts(str);
    
    ip4addr_ntoa_r((ip4_addr_t *) &gw.addr, str_tmp, sizeof(str_tmp));
    debugf("GW  :%s", str_tmp);
    snprintf(str, sizeof(str), "GW  :%s \r\n", str_tmp);
    at_wifi_puts(str);

    ip4addr_ntoa_r((ip4_addr_t *) &dns.addr, str_tmp, sizeof(str_tmp));
    debugf("DNS  :%s", str_tmp);
    snprintf(str, sizeof(str), "DNS :%s \r\n", str_tmp);
    at_wifi_puts(str);

}

bool mcu_hw_wifi_connect(char *ssid, char *key) {
  if (active_network_interface == NETWORK_INTERFACE_RTL8152 ||
      active_network_interface == NETWORK_INTERFACE_ASIX) {
    debugf("Ignoring WiFi command since USB Ethernet is active");
    if (!(network_status & NETWORK_STATUS_WIFI_AUTO))
      at_wifi_puts("WiFi not available\r\n");
    return false;
  }

  if (!(network_status & NETWORK_STATUS_TCPIP_INIT)) {
    debugf("Ignoring WiFi command since TCP stack is not initialized");
    if (!(network_status & NETWORK_STATUS_WIFI_AUTO))
      at_wifi_puts("TCPIP not available\r\n");
    return false;
  }

  debugf("WiFi: connect to '%s'", ssid);
  
  if (!(network_status & NETWORK_STATUS_WIFI_AUTO))
    at_wifi_puts("WiFI: Connecting...");
  if (wifi_mgmr_sta_state_get() == 1) {
    if (wifi_sta_disconnect() != 0) {
      debugf("Failed to disconnect previous WiFi connection");
      return false;
    }
    wifi_lost_ip();
  }

  if (0 != wifi_connect_with_network_config(ssid, key)) {
    debugf("\r\nWiFI: STA failed!");
    if (!(network_status & NETWORK_STATUS_WIFI_AUTO))
      at_wifi_puts("\r\nWiFI: Connection failed!\r\n");
    return false;
  } else {
    wait4event(4);
    if (active_network_interface == NETWORK_INTERFACE_WIFI &&
        wifi_mgmr_sta_state_get() == 1 && (network_status & NETWORK_STATUS_HAS_ADDR)) {
      active_network_interface = NETWORK_INTERFACE_WIFI;
      network_status |= NETWORK_STATUS_TCPIP_INIT | NETWORK_STATUS_WIFI | NETWORK_STATUS_UP | NETWORK_STATUS_HAS_ADDR;
      if (!(network_status & NETWORK_STATUS_WIFI_AUTO)) {
        at_wifi_puts("\r\nWiFI: Connected\r\n");
        wifi_info();
      }
    } else {
      if (wifi_reconnect_enabled) {
        debugf("WiFi connection timed out; SDK will retry in background");
        if (!(network_status & NETWORK_STATUS_WIFI_AUTO))
          at_wifi_puts("\r\nWiFI: Connection timed out; retrying in background\r\n");
      } else {
        debugf("WiFi connection interrupted");
        if (!(network_status & NETWORK_STATUS_WIFI_AUTO))
          at_wifi_puts("\r\nWiFI: Connection interrupted\r\n");
      }
      return false;
      }
    }
  return true;
}

#else
void mcu_hw_wifi_scan(void) {
  at_wifi_puts("WiFi not available\r\n");
}

bool mcu_hw_wifi_connect(char *ssid, char *key) {
  (void)ssid;
  (void)key;
  at_wifi_puts("WiFi not available\r\n");
  return false;
}

void mcu_hw_wifi_auto_connect(void) {
}
#endif

static bool network_available(void) {
  // Require TCP/IP init and either a link-up indication or a valid IP address.
  if(!(network_status & NETWORK_STATUS_TCPIP_INIT) ||
     !((network_status & NETWORK_STATUS_UP) ||
       (network_status & NETWORK_STATUS_HAS_ADDR))) {

    if(!(network_status & NETWORK_STATUS_TCPIP_INIT)) {
      debugf("Ignoring command since TCP stack is not initialized");
      at_wifi_puts("TCPIP not available\r\n");
    } else if(!((network_status & NETWORK_STATUS_UP) ||
                (network_status & NETWORK_STATUS_HAS_ADDR))) {
      debugf("Ignoring command since network is down or disconnected");
      at_wifi_puts("Network not available\r\n");
    }    
    return false;
  }  
  return true;
}

static struct tcp_pcb *tcp_pcb = NULL;

static err_t mcu_tcp_connected( __attribute__((unused)) void *arg, __attribute__((unused)) struct tcp_pcb *tpcb, err_t err) {
  if (err != ERR_OK) {
    debugf("connect failed %d", err);
    return ERR_OK;
  }
  
  debugf("Connected");
  at_wifi_puts("Connected\r\n");
  network_status |= NETWORK_STATUS_TCP_CONNECTED;
  return ERR_OK;
}

static void mcu_tcp_err(__attribute__((unused)) void *arg, err_t err) {
  if( err == ERR_RST) {
    debugf("tcp connection reset");
    at_wifi_puts("\r\nNO CARRIER\r\n");
    wifi_state = WIFI_STATE_DISCONNECTED;
    network_status &= ~NETWORK_STATUS_TCP_CONNECTED;
  } else if (err == ERR_ABRT) {
    debugf("err abort");
    at_wifi_puts("Connection failed\r\n");
    wifi_state = WIFI_STATE_DISCONNECTED;
    network_status &= ~NETWORK_STATUS_TCP_CONNECTED;
  } else {
    debugf("tcp_err %d", err);
  }
}

err_t mcu_tcp_recv(__attribute__((unused)) void *arg, struct tcp_pcb *tpcb, struct pbuf *p, __attribute__((unused)) err_t err) {
  if (!p) {
    debugf("No data, disconnected?");
    at_wifi_puts("\r\nNO CARRIER\r\n");
    wifi_state = WIFI_STATE_DISCONNECTED;
    network_status &= ~NETWORK_STATUS_TCP_CONNECTED;
    return ERR_OK;
  }

  if (p->tot_len > 0) {
    for (struct pbuf *q = p; q != NULL; q = q->next)
      at_wifi_puts_n(q->payload, q->len);
    
    tcp_recved(tpcb, p->tot_len);
  }
  pbuf_free(p);
  
  return ERR_OK;
}

static void mcu_tcp_connect(const ip_addr_t *ipaddr, int port) {
  if(!network_available()) return;

  debugf("Connecting to IP %s %d", ipaddr_ntoa(ipaddr), port);
  // the address was resolved and we can connect
  tcp_pcb = tcp_new_ip_type(IP_GET_TYPE(ipaddr));
  if (!tcp_pcb) {    
    debugf("Unable to create pcb");
    at_wifi_puts("Connection failed!\r\n");
  }

  tcp_recv(tcp_pcb, mcu_tcp_recv);
  tcp_err(tcp_pcb, mcu_tcp_err);
  
  err_t err = tcp_connect(tcp_pcb, ipaddr, port, mcu_tcp_connected);

  if(err) {
    debugf("tcp_connect() failed"); 
    at_wifi_puts("Connection failed!\r\n");
  } else
    wifi_state = WIFI_STATE_CONNECTING;    
}

void mcu_hw_tcp_disconnect(void) {
  if(!network_available()) return;

  if(!(network_status & NETWORK_STATUS_TCP_CONNECTED))
    at_wifi_puts("Not connected!\r\n");
  else
    tcp_close(tcp_pcb);
}

// Call back with a DNS result
static void dns_found(__attribute__((unused)) const char *hostname, const ip_addr_t *ipaddr, void *arg) {
  if (ipaddr) {
    at_wifi_puts("Using address ");
    at_wifi_puts(ipaddr_ntoa(ipaddr));
    at_wifi_puts("\r\n");

    mcu_tcp_connect(ipaddr, *(int*)arg);
  } else
    at_wifi_puts("Cannot resolve host\r\n");
}

void mcu_hw_tcp_connect(char *host, int port) {
  static int lport;
  static ip_addr_t address;

  if(!network_available()) return;

  lport = port;
  debugf("connecting to %s %d", host, lport);
  
  int err = dns_gethostbyname(host, &address, dns_found, &lport);

  if(err != ERR_OK && err != ERR_INPROGRESS) {
    debugf("DNS error");
    at_wifi_puts("Cannot resolve host\r\n");
    return;
  }

  if(err == ERR_OK)
    mcu_tcp_connect(&address, port);

  else if(err == ERR_INPROGRESS) 
    debugf("DNS in progress");
}

bool mcu_hw_tcp_data(unsigned char byte) {
  if(network_status & NETWORK_STATUS_TCP_CONNECTED) {
    err_t err = tcp_write(tcp_pcb, &byte, 1, TCP_WRITE_FLAG_COPY);
    if (err != ERR_OK) debugf("Failed to write data %d", err);

    return true;
  }
    
  return false;  // data has not been processed (we are not connected)
}

/* The SDK SYSINIT already starts the FreeRTOS scheduler before main() runs,
   so there is nothing left to start here. */
void mcu_hw_main_loop(void) {
}

/* ========================================================================= */
/* ======                              JTAG                           ====== */
/* ========================================================================= */


static bool jtag_is_active = false;

#ifdef ENABLE_JTAG
#ifdef DEBUG_TAP
#define JTAG_STATE_TEST_LOGIC_RESET  0
#define JTAG_STATE_RUN_TEST_IDLE     1
#define JTAG_STATE_SELECT_DR_SCAN    2
#define JTAG_STATE_CAPTURE_DR        3
#define JTAG_STATE_SHIFT_DR          4
#define JTAG_STATE_EXIT1_DR          5
#define JTAG_STATE_PAUSE_DR          6
#define JTAG_STATE_EXIT2_DR          7
#define JTAG_STATE_UPDATE_DR         8
#define JTAG_STATE_SELECT_IR_SCAN    9
#define JTAG_STATE_CAPTURE_IR       10
#define JTAG_STATE_SHIFT_IR         11
#define JTAG_STATE_EXIT1_IR         12
#define JTAG_STATE_PAUSE_IR         13
#define JTAG_STATE_EXIT2_IR         14
#define JTAG_STATE_UPDATE_IR        15

// state flow table, telling which state follows onto which state depending on TMS
const struct state_flow_S {
  uint8_t tms[2];
  const char *name;  
} state_flow[] = {
  //  next state when TMS == 0    next state when TMS == 1      state name
  { {JTAG_STATE_RUN_TEST_IDLE, JTAG_STATE_TEST_LOGIC_RESET }, "Test-Logic-Reset" }, // 0
  { {JTAG_STATE_RUN_TEST_IDLE, JTAG_STATE_SELECT_DR_SCAN   }, "Run-Test/Idle"    }, // 1
  
  { {JTAG_STATE_CAPTURE_DR,    JTAG_STATE_SELECT_IR_SCAN   }, "Select-DR-Scan"   }, // 2
  { {JTAG_STATE_SHIFT_DR,      JTAG_STATE_EXIT1_DR         }, "Capture-DR"       }, // 3
  { {JTAG_STATE_SHIFT_DR,      JTAG_STATE_EXIT1_DR         }, "Shift-DR"         }, // 4
  { {JTAG_STATE_PAUSE_DR,      JTAG_STATE_UPDATE_DR        }, "Exit1-DR"         }, // 5
  { {JTAG_STATE_PAUSE_DR,      JTAG_STATE_EXIT2_DR         }, "Pause-DR"         }, // 6
  { {JTAG_STATE_SHIFT_DR,      JTAG_STATE_UPDATE_DR        }, "Exit2-DR"         }, // 7
  { {JTAG_STATE_RUN_TEST_IDLE, JTAG_STATE_SELECT_DR_SCAN   }, "Update-DR"        }, // 8
  
  { {JTAG_STATE_CAPTURE_IR,    JTAG_STATE_TEST_LOGIC_RESET }, "Select-IR-Scan"   }, // 9
  { {JTAG_STATE_SHIFT_IR,      JTAG_STATE_EXIT1_IR         }, "Capture-IR"       }, // 10
  { {JTAG_STATE_SHIFT_IR,      JTAG_STATE_EXIT1_IR         }, "Shift-IR"         }, // 11
  { {JTAG_STATE_PAUSE_IR,      JTAG_STATE_UPDATE_IR        }, "Exit1-IR"         }, // 12
  { {JTAG_STATE_PAUSE_IR,      JTAG_STATE_EXIT2_IR         }, "Pause-IR"         }, // 13
  { {JTAG_STATE_SHIFT_IR,      JTAG_STATE_UPDATE_IR        }, "Exit2-IR"         }, // 14
  { {JTAG_STATE_RUN_TEST_IDLE, JTAG_STATE_SELECT_DR_SCAN   }, "Update-IR"        }  // 15
};

static uint8_t tap_state = JTAG_STATE_TEST_LOGIC_RESET;
static uint8_t tap_ir_bits;
static uint32_t tap_ir;
static uint32_t tap_dr_bits;
static uint8_t tap_dr[4], tap_dr_byte;  // we capture only the first 32 bits
static uint32_t tap_dr_sum;

const struct gowin_ir_S {
  int ir;
  const char *name;  
} gowin_ir[] = {
  { 0x00, "Bypass" },
  { 0x02, "Noop" },
  { 0x03, "Read SRAM" },
  { 0x05, "Erase SRAM" },
  { 0x09, "XFER Done" },
  { 0x11, "IDCode" },
  { 0x12, "Address Init" },
  { 0x13, "UserCode" },
  { 0x15, "ConfigEnable" },
  { 0x16, "Transfer SPI" },
  { 0x17, "Transfer Bitstream" },
  { 0x21, "Program Key" },  
  { 0x23, "Security" },  
  { 0x24, "Program EFuse" },  
  { 0x25, "Read Key" },
  { 0x29, "Program Key" },  
  { 0x3a, "ConfigDisable" },
  { 0x3c, "Reconfig" },
  { 0x3d, "BSCAN 2 SPI" },
  { 0x41, "Status" },
  { 0x42, "GAO#1" },
  { 0x43, "GAO#2" },
  { 0x71, "EFlash Program" },  
  { 0x75, "EFlash Erase" },  
  { 0x7a, "Switch to MCU JTAG" },  
  { 0xff, "Bypass" },
  {   -1, "<unknown command>" }  
};

static void jtag_tap_advance_state(uint8_t tms, uint8_t tdi) {
  // capture instruction register write
  if(tap_state == JTAG_STATE_SHIFT_IR) {
    if(tdi) tap_ir |= (1<<tap_ir_bits);
    tap_ir_bits++;
  }
  
  // capture data register write
  if(tap_state == JTAG_STATE_SHIFT_DR) {
    if(tdi && ((tap_dr_bits/8)<sizeof(tap_dr)))
      tap_dr[tap_dr_bits/8] |= (1<<(tap_dr_bits&7));

    // update sum, whenever the last bit of a byte
    // has been written
    if(tdi) tap_dr_byte |= (1<<(tap_dr_bits&7));
    if((tap_dr_bits&7) == 7) {
      tap_dr_sum += tap_dr_byte;
      tap_dr_byte = 0;
    }
    
    tap_dr_bits++;
  }

  // check if we'd do into TEST_LOGIC_RESET state
  if(tap_state != JTAG_STATE_TEST_LOGIC_RESET &&
     state_flow[tap_state].tms[tms] == JTAG_STATE_TEST_LOGIC_RESET) {
    jtag_highlight_debugf("TEST LOGIC RESET");
  }
    
  tap_state = state_flow[tap_state].tms[tms];

  // clear IR if we just entered the capture IR state
  if(tap_state == JTAG_STATE_CAPTURE_IR) {
    tap_ir_bits = 0;  
    tap_ir = 0;
  }

  if(tap_state == JTAG_STATE_CAPTURE_DR) {
    tap_dr_bits = 0;
    for(unsigned int i=0;i<sizeof(tap_dr);i++) tap_dr[i] = 0;
    tap_dr_sum = 0;
    tap_dr_byte = 0;
  }
    
  // display IR if we just entered the update IR state
  if(tap_state == JTAG_STATE_UPDATE_IR) {
    // since we know which FPGA we are dealing with, we can disect
    // this even further
    int i;
    for(i=0;gowin_ir[i].ir != -1 && gowin_ir[i].ir != (int)tap_ir;i++);
    jtag_highlight_debugf("IR %02lx/%d: GOWIN %s", tap_ir, tap_ir_bits, gowin_ir[i].name);
  }

  if(tap_state == JTAG_STATE_UPDATE_DR) {
    if(!(tap_dr_bits&7))  jtag_highlight_debugf("DR %lu bytes, sum %ld", tap_dr_bits/8, tap_dr_sum);
    else jtag_highlight_debugf("DR %lu bytes + %lu bits, sum %ld", tap_dr_bits/8, tap_dr_bits&7, tap_dr_sum);
    hexdump(tap_dr, sizeof(tap_dr));
  }
}

#ifdef DEBUG_JTAG
static const char *jtag_tap_state_name(void) {
  return state_flow[tap_state].name;
}
#endif
#endif

bool mcu_hw_jtag_is_active(void) {
  return jtag_is_active;
}

void mcu_hw_fpga_resume_spi(void);

void mcu_hw_jtag_set_pins(uint8_t dir, uint8_t data) {
  gpio = bflb_device_get_by_name("gpio");
  spi_dev = bflb_device_get_by_name("spi0");

  if((dir & 0x0f) == 0x00 && (data == 0x00)) {
    mcu_hw_fpga_resume_spi();  // release JTAG and resume SPI operation
  } else  
  // check if the pin direction pattern matches JTAG mode
  if((dir & 0x0f) == 0x0b) {
    debugf("SPI deinit and JTAG activation");

   jtag_is_active = true;
   stop_hid();
   vTaskDelay(pdMS_TO_TICKS(250));

   bflb_irq_disable(gpio->irq_num);
#if !defined(TANG_NANO20K) && !defined(TANG_NANO20K_V3923) && !defined(M0S_DOCK) && !defined(MINI20K_BL618)
    bflb_gpio_deinit(gpio, SPI_PIN_MISO);
    bflb_gpio_deinit(gpio, SPI_PIN_MOSI);
    bflb_gpio_deinit(gpio, SPI_PIN_SCK);
    bflb_gpio_deinit(gpio, SPI_PIN_CSN);
#endif

    bflb_gpio_deinit(gpio, PIN_JTAG_TCK);
    bflb_gpio_deinit(gpio, PIN_JTAG_TDI);
    bflb_gpio_deinit(gpio, PIN_JTAG_TMS);
    bflb_gpio_deinit(gpio, PIN_JTAG_TDO);

    bflb_gpio_init(gpio, PIN_JTAG_TCK, GPIO_OUTPUT | GPIO_FLOAT | GPIO_SMT_EN | GPIO_DRV_3);
    bflb_gpio_init(gpio, PIN_JTAG_TDO, GPIO_INPUT  | GPIO_FLOAT | GPIO_SMT_EN | GPIO_DRV_3);
    bflb_gpio_init(gpio, PIN_JTAG_TDI, GPIO_OUTPUT | GPIO_FLOAT | GPIO_SMT_EN | GPIO_DRV_3);
    bflb_gpio_init(gpio, PIN_JTAG_TMS, GPIO_OUTPUT | GPIO_FLOAT | GPIO_SMT_EN | GPIO_DRV_3);
#if !defined(TANG_NANO20K) && !defined(TANG_NANO20K_V3923) && !defined(M0S_DOCK) && !defined(MINI20K_BL618)
    bflb_gpio_set(gpio, PIN_JTAGSEL); // select JTAG mode
    sys_jtagsel(true);    
#endif
    
#ifdef DEBUG_JTAG
    jtag_debugf("DIR pattern matches JTAG");
#endif
    // JTAG may actually be disabled on the FPGA. Try to detect the
    // FPGA and if none is detected, try to reconfigure it

    // send a bunch of 1's to return into Test-Logic-Reset state.
    mcu_hw_jtag_tms(1, 0b11111, 5);
  
    // send TMS 0/1/0/0 to get into SHIFT-DR state
    mcu_hw_jtag_tms(1, 0b0010, 4);

    // shift data into DR
    uint32_t lidcode;
    mcu_hw_jtag_data(NULL, (uint8_t*)&lidcode, 32);
    
    // finally return into Test-Logic-Reset state.
    mcu_hw_jtag_tms(1, 0b11111, 5);
  
    jtag_debugf("IDCODE = %08lx", lidcode);

    // anything bit all 1's or all 0's indicates that JTAG seems to
    // be working
    if((lidcode == 0xffffffff) || (lidcode == 0x00000000)) {
      jtag_highlight_debugf("JTAG doesn't seem to work. Forcing non-flash reconfig");
      mcu_hw_fpga_reconfig(false);
      return;
    }
  } else
    jtag_is_active = false;
}

// send up to 8 TMS bits with a given fixed TDI state
uint8_t mcu_hw_jtag_tms(uint8_t tdi, uint8_t data, int len) {
  int dlen = len & 7;
  uint8_t mask = 1;
  uint8_t rx = 0;

  if(tdi) bflb_gpio_set(gpio, PIN_JTAG_TDI); else bflb_gpio_reset(gpio, PIN_JTAG_TDI);

  while(len--) {
    if ((data & mask)?1:0) bflb_gpio_set(gpio, PIN_JTAG_TMS); else bflb_gpio_reset(gpio, PIN_JTAG_TMS);
    bflb_gpio_set(gpio, PIN_JTAG_TCK);

#ifdef DEBUG_TAP
    jtag_tap_advance_state((data & mask)?1:0, tdi);
#ifdef DEBUG_JTAG
    jtag_debugf("TMS %d TDI %d TDO %d -> %s", (data & mask)?1:0, tdi, bflb_gpio_read(gpio,PIN_JTAG_TDO),
    jtag_tap_state_name());
#endif
#else
#ifdef DEBUG_JTAG
    jtag_debugf("TMS %d TDI %d TDO %d", (data & mask)?1:0, tdi, bflb_gpio_read(gpio, PIN_JTAG_TDO));
#endif
#endif
    
    if(bflb_gpio_read(gpio, PIN_JTAG_TDO)) rx |= mask;
    bflb_gpio_reset(gpio, PIN_JTAG_TCK);

    mask <<= 1;
  }

  // adjust for the fact that we aren't really shifting
  rx <<= 8-dlen;
  return rx;
}

void mcu_hw_jtag_data(uint8_t *txd, uint8_t *rxd, int len) {
  uint8_t mask = 1;
  int dlen = len & 7;

#ifdef DEBUG_TAP
  // data transmissions are only expected in states SHIFT_DR and SHIFT_IR
  if((tap_state != JTAG_STATE_SHIFT_IR) && (tap_state != JTAG_STATE_SHIFT_DR))
    jtag_debugf("Warning: data i/o in non-shifting state %d!", tap_state);
#endif

  // data transmission always keeps TMS at zero
  bflb_gpio_reset(gpio, PIN_JTAG_TMS);
  
  // special version for txd-only with a multiple of 8 bits
  // as that's the most common case
  if(txd && !rxd && !(len&7)) {
#ifdef DEBUG_TAP
    for(int i=0;i<len;i++)
      jtag_tap_advance_state(0, txd[i>>3] & (1<<(i&7)));
#endif

  len >>= 3;
  while(len--) {
      // set data bit and clock tck at once
      if (*txd & 0x01) bflb_gpio_set(gpio, PIN_JTAG_TDI); else bflb_gpio_reset(gpio, PIN_JTAG_TDI);
      bflb_gpio_set(gpio, PIN_JTAG_TCK); bflb_gpio_reset(gpio, PIN_JTAG_TCK);
      if (*txd & 0x02) bflb_gpio_set(gpio, PIN_JTAG_TDI); else bflb_gpio_reset(gpio, PIN_JTAG_TDI);
      bflb_gpio_set(gpio, PIN_JTAG_TCK); bflb_gpio_reset(gpio, PIN_JTAG_TCK);
      if (*txd & 0x04) bflb_gpio_set(gpio, PIN_JTAG_TDI); else bflb_gpio_reset(gpio, PIN_JTAG_TDI);
      bflb_gpio_set(gpio, PIN_JTAG_TCK); bflb_gpio_reset(gpio, PIN_JTAG_TCK);
      if (*txd & 0x08) bflb_gpio_set(gpio, PIN_JTAG_TDI); else bflb_gpio_reset(gpio, PIN_JTAG_TDI);
      bflb_gpio_set(gpio, PIN_JTAG_TCK); bflb_gpio_reset(gpio, PIN_JTAG_TCK);
      if (*txd & 0x10) bflb_gpio_set(gpio, PIN_JTAG_TDI); else bflb_gpio_reset(gpio, PIN_JTAG_TDI);
      bflb_gpio_set(gpio, PIN_JTAG_TCK); bflb_gpio_reset(gpio, PIN_JTAG_TCK);
      if (*txd & 0x20) bflb_gpio_set(gpio, PIN_JTAG_TDI); else bflb_gpio_reset(gpio, PIN_JTAG_TDI);
      bflb_gpio_set(gpio, PIN_JTAG_TCK); bflb_gpio_reset(gpio, PIN_JTAG_TCK);
      if (*txd & 0x40) bflb_gpio_set(gpio, PIN_JTAG_TDI); else bflb_gpio_reset(gpio, PIN_JTAG_TDI);
      bflb_gpio_set(gpio, PIN_JTAG_TCK); bflb_gpio_reset(gpio, PIN_JTAG_TCK);
      if (*txd & 0x80) bflb_gpio_set(gpio, PIN_JTAG_TDI); else bflb_gpio_reset(gpio, PIN_JTAG_TDI);
      bflb_gpio_set(gpio, PIN_JTAG_TCK); bflb_gpio_reset(gpio, PIN_JTAG_TCK);
      txd++;
    }
  } else {  
    while(len) {
      // send 1 of nothing was given
      int tx_bit = txd?((*txd & mask)?1:0):1;
      // set data bit and clock tck at once
      if (tx_bit) bflb_gpio_set(gpio, PIN_JTAG_TDI); else bflb_gpio_reset(gpio, PIN_JTAG_TDI);
      bflb_gpio_set(gpio, PIN_JTAG_TCK);
      
#ifdef DEBUG_TAP
      jtag_tap_advance_state(0, tx_bit);
#endif
      
#ifdef DEBUG_JTAG
      jtag_debugf("TMS 0 TDI %d TDO %d", tx_bit, bflb_gpio_read(gpio, PIN_JTAG_TDO));
#endif

      if(rxd) {
	// shift in from lsb
	if(bflb_gpio_read(gpio, PIN_JTAG_TDO)) *rxd |=  mask;
  else                       *rxd &= ~mask;
      }
      bflb_gpio_reset(gpio, PIN_JTAG_TCK);

      // advance bit mask
      mask <<= 1;
      if(!mask) {
	mask = 0x01;
	if(rxd) rxd++;      
      if(txd) txd++;
      }
      len--;
    }    
  }
    
  // We aren't really shifting, but instead setting bits
  // via mask. This makes a difference for the last byte
  // when not reading all 8 bits
  if(dlen && rxd) {
    // jtag_highlight_debugf("last byte %02x, rshift = %d", *rxd, dlen);
    *rxd <<= 8-dlen;
  }
}

#if defined(TANG_NANO20K) || defined(TANG_NANO20K_V3923)
#define JTAG_TDI_BIT  (12)
#define JTAG_TCK_BIT  (10)
#define JTAG_TMS_BIT  (16)
#else
#define JTAG_TDI_BIT  (3)
#define JTAG_TCK_BIT  (1)
#define JTAG_TMS_BIT  (0)
#endif

// These macros write TDI, TCK and TMS in one step
#define JTAG_DATA_BIT(byte, bit)  (((bit) > JTAG_TDI_BIT)?(((byte) & (1<<(bit))) >> ((bit)-JTAG_TDI_BIT)):(((byte) & (1<<(bit))) << (JTAG_TDI_BIT-(bit))))
#define JTAG_WRITE_BIT(byte, bit, tms) {				\
    *reg_gpio0_31 = JTAG_DATA_BIT((byte),(bit)) | ((tms)?(1<<JTAG_TMS_BIT):0);	\
    *reg_gpio0_31 = JTAG_DATA_BIT((byte),(bit)) | (1<<JTAG_TCK_BIT) | ((tms)?(1<<JTAG_TMS_BIT):0); }

void mcu_hw_jtag_writeTDI_msb_first_gpio_out_mode(uint8_t *tx, unsigned int bytes, bool end) {
	for (int i = 0; i < bytes; i++) {
		uint8_t byte = tx[i];		
		JTAG_WRITE_BIT(byte, 7, 0);
		JTAG_WRITE_BIT(byte, 6, 0);
		JTAG_WRITE_BIT(byte, 5, 0);
		JTAG_WRITE_BIT(byte, 4, 0);
		JTAG_WRITE_BIT(byte, 3, 0);
		JTAG_WRITE_BIT(byte, 2, 0);
		JTAG_WRITE_BIT(byte, 1, 0);
		JTAG_WRITE_BIT(byte, 0, i == bytes-1 && end);    // set TMS on last bit
	}
}

static void mcu_hw_jtag_init(void) {
  // -------- init FPGA control pins ---------
}

void mcu_hw_fpga_reconfig(bool run) {
  // trigger FPGA reconfiguration
#ifdef PIN_nCFG 
  bflb_gpio_deinit(gpio, PIN_nCFG);
  bflb_gpio_init(gpio, PIN_nCFG, GPIO_OUTPUT | GPIO_PULLUP | GPIO_SMT_EN | GPIO_DRV_0);
  bflb_gpio_reset(gpio, PIN_nCFG); vTaskDelay(pdMS_TO_TICKS(1));
  bflb_gpio_set(gpio, PIN_nCFG); vTaskDelay(pdMS_TO_TICKS(100));

  bflb_gpio_deinit(gpio, PIN_nCFG);
  bflb_gpio_init(gpio, PIN_nCFG, GPIO_INPUT | GPIO_PULLUP | GPIO_SMT_EN);
#else
  if(!jtag_open()) {
    jtag_debugf("FPGA not detected");
  } else {
    gowin_fpgaReset(); // JTAG-based reset/reconfig
   }
  jtag_close();
#endif
}

void mcu_hw_fpga_resume_spi(void) {
  gpio = bflb_device_get_by_name("gpio");
  debugf("disable JTAG and resume SPI");

  bflb_gpio_deinit(gpio, PIN_JTAG_TCK);
  bflb_gpio_deinit(gpio, PIN_JTAG_TDI);
  bflb_gpio_deinit(gpio, PIN_JTAG_TMS);
  bflb_gpio_deinit(gpio, PIN_JTAG_TDO);

#if !defined(TANG_NANO20K) && !defined(TANG_NANO20K_V3923) && !defined(M0S_DOCK) && !defined(MINI20K_BL618)
  bflb_gpio_init(gpio, SPI_PIN_MISO, GPIO_FUNC_SPI0 | GPIO_ALTERNATE | GPIO_PULLUP | GPIO_SMT_EN | GPIO_DRV_3);
  bflb_gpio_init(gpio, SPI_PIN_MOSI, GPIO_FUNC_SPI0 | GPIO_ALTERNATE | GPIO_PULLUP | GPIO_SMT_EN | GPIO_DRV_3);
  bflb_gpio_init(gpio, SPI_PIN_SCK, GPIO_FUNC_SPI0 | GPIO_ALTERNATE | GPIO_PULLUP | GPIO_SMT_EN | GPIO_DRV_3);
  bflb_gpio_init(gpio, SPI_PIN_CSN, GPIO_OUTPUT | GPIO_PULLUP | GPIO_SMT_EN | GPIO_DRV_3);
  bflb_gpio_set(gpio, SPI_PIN_CSN);

  bflb_gpio_reset(gpio, PIN_JTAGSEL);
  sys_jtagsel(false);    
#endif

#ifdef TANG_CONSOLE60K
  struct bflb_device_s *sdh;
  sdh = bflb_device_get_by_name("sdh");

  bflb_sdh_sta_int_en(sdh, 0xffffffff, false);
  GLB_AHB_MCU_Software_Reset(GLB_AHB_MCU_SW_EXT_SDH);
#endif
  bflb_gpio_int_clear(gpio, SPI_PIN_IRQ);
  bflb_irq_enable(gpio->irq_num);
  jtag_is_active = false;
}
void mcu_hw_jtag_toggleClk(uint32_t clk_len)
{
  // the output register still holds the last bit of the previous bitstream, with TMS
  // high. TMS goes low first, so the clocks stay in RUN-TEST/IDLE (an SRAM erase needs
  // them there), and TCK comes from the board's pin.
  uint32_t idle = *reg_gpio0_31 & ~((1u << JTAG_TMS_BIT) | (1u << JTAG_TCK_BIT));
  *reg_gpio0_31 = idle;
  mcu_hw_jtag_enter_gpio_out_mode();

  for (uint32_t i = 0; i < clk_len; i++) {
    *reg_gpio0_31 = idle;                         // TCK=0
    *reg_gpio0_31 = idle | (1u << JTAG_TCK_BIT);  // TCK=1
  }

  mcu_hw_jtag_exit_gpio_out_mode();
}

#endif

// USB host MSC support
static TaskHandle_t usbh_msc_handle = NULL;
static bool usb_msc_mounted = false;

// bouffalo sdk does not expect sd card _and_ usbh msc to be enabled at the same time
extern void fatfs_usbh_driver_register(struct usbh_msc *msc_class);
extern void fatfs_usbh_driver_unregister(struct usbh_msc *msc_class);

#define USBH_MSC_READY_TIMEOUT_MS 5000
#define USBH_MSC_READY_RETRY_MS   250

static void usbh_msc_thread(void *arg)
{
  int ret = -1;
  struct usbh_msc *msc_class = (struct usbh_msc *)arg;

  for (uint32_t start = bflb_mtimer_get_time_ms();
       msc_class->hport->connected && bflb_mtimer_get_time_ms() - start < USBH_MSC_READY_TIMEOUT_MS;
       vTaskDelay(pdMS_TO_TICKS(USBH_MSC_READY_RETRY_MS))) {
    ret = usbh_msc_scsi_init(msc_class);
    if (ret == 0) break;
  }
  if (ret < 0) {
      sdc_debugf("scsi_init error,ret:%d", ret);
      goto delete;
  }

  fatfs_usbh_driver_register(msc_class);

  usb_msc_mounted = true;
  menu_notify(MENU_EVENT_USB_MOUNTED);

    // clang-format off
delete:
    vTaskDelete(NULL);
    // clang-format on
}

void usbh_msc_run(struct usbh_msc *msc_class)
{
  // short-lived task (scsi init + fatfs register), keep the stack small as the
  // device may be enumerated while wifi/wpa is under heavy heap pressure
  if (xTaskCreate(usbh_msc_thread, "usbh_msc", 1024, msc_class,
                  CONFIG_USBHOST_PSC_PRIO - 1, &usbh_msc_handle) != pdPASS) {
    usbh_msc_handle = NULL;
    usb_debugf("usbh_msc: task creation failed\r\n");
  }
}

volatile size_t xMallocFailedSize = 0;

// overrides the SDK's weak hook to report the heap state before aborting
void vApplicationMallocFailedHook(void)
{
  usb_debugf("vApplicationMallocFailedHook: request %u bytes, task %s\r\n",
         (unsigned)xMallocFailedSize, pcTaskGetName(NULL));

  for (uint32_t i = 0; i < CONFIG_MM_HEAP_COUNT; i++) {
    mm_heap_t *heap = g_mem_manager.heaps[i];
    if (!heap || !heap->is_active) continue;

    const mm_allocator_t *allocator = g_mem_manager.allocators[heap->allocator_id];
    if (!allocator || !allocator->get_usage_info) continue;

    struct mm_usage_info usage;
    uintptr_t flags = mm_lock_save();
    allocator->get_usage_info(heap, &usage);
    mm_unlock_restore(flags);

    usb_debugf("  heap %u (%s): total %u, free %u, largest free block %u\r\n",
           (unsigned)i, heap->name, (unsigned)usage.total_size,
           (unsigned)usage.free_size, (unsigned)usage.max_free_size);
  }

  abort();
}

void usbh_msc_stop(struct usbh_msc *msc_class)
{
  fatfs_usbh_driver_unregister(msc_class);
  menu_notify(MENU_EVENT_USB_UMOUNTED);
  usb_msc_mounted = false;
}

#ifdef CONFIG_BFLOG
__attribute__((weak)) uint64_t bflog_clock(void)
{
    return bflb_mtimer_get_time_us();
}

__attribute__((weak)) uint32_t bflog_time(void)
{
    return BFLB_RTC_TIME2SEC(bflb_rtc_get_time(rtc));
}

__attribute__((weak)) char *bflog_thread(void)
{
    return "";
}
#endif

#ifdef CONFIG_FATFS
#include "bflb_timestamp.h"
__attribute__((weak)) uint32_t get_fattime(void)
{
    bflb_timestamp_t tm;

    bflb_timestamp_utc2time(BFLB_RTC_TIME2SEC(bflb_rtc_get_time(rtc)), &tm);

    return ((uint32_t)(tm.year - 1980) << 25) /* Year 2015 */
           | ((uint32_t)tm.mon << 21)         /* Month 1 */
           | ((uint32_t)tm.mday << 16)        /* Mday 1 */
           | ((uint32_t)tm.hour << 11)        /* Hour 0 */
           | ((uint32_t)tm.min << 5)          /* Min 0 */
           | ((uint32_t)tm.sec >> 1);         /* Sec 0 */
}
#endif

#ifndef CONFIG_CONSOLE_WO
  SHELL_CMD_EXPORT_ALIAS(lsusb, lsusb, ls usb);
#endif

void mcu_hw_upload_core(char *name) {
  debugf("Request to upload core %s", name);
#ifdef ENABLE_JTAG
  uint64_t start;
  FATFS fs;
  FRESULT res = FR_NOT_READY;

  if (strstr(name, "/sd/") != NULL) {
#if defined(TANG_CONSOLE60K) || defined(TANG_MEGA60K)
    f_mount(NULL, "/sd", 1);
    sdc_direct_init();
    start = bflb_mtimer_get_time_ms();
    while ((res = f_mount(&fs, "/sd", 1)) != FR_OK && bflb_mtimer_get_time_ms() - start < 500)
      bflb_mtimer_delay_ms(100);
    if (res == FR_OK) {
        sdc_debugf("SD card mounted");
        gowin_upload_core(name);
        f_mount(NULL, "/sd", 1);
      } else {
        sdc_debugf("SD card not found...");
    }
    sdc_direct_release();
#endif
  } else {
      f_mount(NULL, "/usb", 1);
      start = bflb_mtimer_get_time_ms();
      while ((res = f_mount(&fs, "/usb", 1)) != FR_OK && bflb_mtimer_get_time_ms() - start < USBH_MSC_READY_TIMEOUT_MS)
        bflb_mtimer_delay_ms(100);
      if (res != FR_OK) {
          debugf("failed to mount USB drive");
      } else {
          debugf("USB drive mounted");
	  gowin_upload_core(name);
          f_mount(NULL, "/usb", 1);
        }
  }
#else
  fatal_debugf("JTAG not enabled!");
#endif // ENABLE_JTAG
}

bool mcu_hw_usb_msc_present(void) {
  return usb_msc_mounted;
}

/* Number of seconds between 1970 and Feb 7, 2036 06:28:16 UTC (epoch 1) */
#define DIFF_SEC_1970_2036          ((u32_t)2085978496L)

void sntp_set_system_time(u32_t sec) {
  debugf("%s(%lu)", __FUNCTION__, sec);

  time_t ut = sec + 3600 * inifile_config_get_int("ntp", "timezone", 0);
  struct tm* timeinfo = gmtime(&ut);

  // time is UTC ...
  debugf(" YEAR:     %u", 1900 + timeinfo->tm_year);
  debugf(" MONTH:    %u", 1 + timeinfo->tm_mon);
  debugf(" DAY:      %u", timeinfo->tm_mday);
  debugf(" WEEK DAY: %u", timeinfo->tm_wday);
  debugf(" HOUR:     %u", timeinfo->tm_hour);
  debugf(" MINUTE:   %u", timeinfo->tm_min);
  debugf(" SECOND:   %u", timeinfo->tm_sec);
  debugf(" DST:      %s", timeinfo->tm_isdst?"true":"false");

  // send time into core
  sys_set_time(SYS_TIME_FLAGS_NTP | ( timeinfo->tm_isdst?SYS_TIME_FLAGS_DST:0),
	       timeinfo->tm_year, timeinfo->tm_mon, timeinfo->tm_mday + (timeinfo->tm_wday << 5),
	       timeinfo->tm_hour, timeinfo->tm_min, timeinfo->tm_sec);
}

ip_addr_t g_ipaddr;
ip_addr_t g_netmask;
ip_addr_t g_gateway;

static void usbh_lwip_netif_link_callback(struct netif *netif)
{
  if (netif != active_network_netif) return;

  debugf("USB netif link status changed %s", netif_is_link_up(netif) ? "up" : "down");
  if (netif_is_link_up(netif)) {
    network_status |= NETWORK_STATUS_UP;
    if (network_uses_dhcp()) {
      if (dhcp_handle)
        xTimerStart(dhcp_handle, 0);
    } else {
      network_apply_static_ipv4(netif);
    }
  } else {
    if (active_network_interface != NETWORK_INTERFACE_WIFI) {
      network_status &= ~(NETWORK_STATUS_UP | NETWORK_STATUS_HAS_ADDR |
                          NETWORK_STATUS_TCP_CONNECTED);
      menu_notify_network_disconnected();
    }
    if (network_uses_dhcp()) {
      dhcp_stop(netif);
      dhcp_cleanup(netif);
    }
  }
}

static void usbh_lwip_netif_status_callback(struct netif *netif)
{
  if (netif != active_network_netif) return;

  debugf("USB netif status changed %s", ip4addr_ntoa(netif_ip4_addr(netif)));

  if (!ip4_addr_isany_val(*netif_ip4_addr(netif))) {
    if (!(network_status & NETWORK_STATUS_HAS_ADDR)) {
      debugf("just got an ip address");
      menu_notify_ip(ip4addr_ntoa(netif_ip4_addr(netif)));
#if LWIP_SNTP
      if (!(network_status & NETWORK_STATUS_SNTP_STARTED)) {
        network_status |= NETWORK_STATUS_SNTP_STARTED;
#if SNTP_SERVER_DNS
        if (ip_addr_isany(sntp_getserver(0)) && sntp_getservername(0) == NULL)
          sntp_setservername(0, SNTP_FALLBACK_SERVER);
#endif
        sntp_init();
      } else {
        debugf("sntp already started");
      }
#else
      network_status |= NETWORK_STATUS_SNTP_STARTED;
#endif
    }

    network_status |= NETWORK_STATUS_HAS_ADDR;
  } else {
    network_status &= ~NETWORK_STATUS_HAS_ADDR;
    menu_notify_network_disconnected();
  }
}

void usbh_lwip_eth_output_common(struct pbuf *p, uint8_t *buf)
{
    struct pbuf *q;
    uint8_t *buffer;

    buffer = buf;
    for (q = p; q != NULL; q = q->next) {
        usb_memcpy(buffer, q->payload, q->len);
        buffer += q->len;
    }
}

void usbh_lwip_eth_input_common(struct netif *netif, uint8_t *buf, uint32_t len)
{
    pbuf_type type = PBUF_RAM;
    err_t err;
    struct pbuf *p;

    p = pbuf_alloc(PBUF_RAW, len, type);
    if (p != NULL) {
        usb_memcpy(p->payload, buf, len);
        err = netif->input(p, netif);
        if (err != ERR_OK) {
            pbuf_free(p);
        }
    } else {
        debugf("No memory to alloc pbuf");
    }
}

static void dhcp_timeout(TimerHandle_t xTimer)
{
    struct netif *netif = (struct netif *)pvTimerGetTimerID(xTimer);
    struct dhcp *dhcp;
    if (netif_is_up(netif)) {

        dhcp = netif_dhcp_data(netif);

        if (dhcp && (dhcp->state == DHCP_STATE_BOUND)) {

            debugf("IPv4 Address     : %s", ipaddr_ntoa(&netif->ip_addr));
            debugf("IPv4 Subnet mask : %s", ipaddr_ntoa(&netif->netmask));
            debugf("IPv4 Gateway     : %s", ipaddr_ntoa(&netif->gw));

            xTimerStop(dhcp_handle, 0);
        }
    } else {
    }
}

static void network_link_monitor(void *arg)
{
    struct netif *netif = (struct netif *)arg;
  enum network_interface interface = active_usb_network_interface;
  bool fallback_requested = false;
  bool asix_status_monitor_started = false;

    while (active_network_netif == netif) {
      bool connected;

      if (interface == NETWORK_INTERFACE_ASIX && asix_status_monitor_started &&
          active_asix) {
        int status = usbh_asix_get_connect_status(active_asix);
        if (status < 0)
          debugf("ASIX link status request failed: %d", status);
      }

      if (interface == NETWORK_INTERFACE_RTL8152) {
        connected = active_rtl8152 &&
                    *(volatile bool *)&active_rtl8152->connect_status;
      } else {
        connected = active_asix &&
                    *(volatile bool *)&active_asix->connect_status;
      }

      if (connected) {
        if (interface == NETWORK_INTERFACE_ASIX)
          asix_status_monitor_started = true;
        fallback_requested = false;
        if (active_network_interface != interface) {
          active_network_interface = interface;
          network_status &= ~NETWORK_STATUS_WIFI;
        }
        if (!netif_is_link_up(netif)) {
          netif_set_default(netif);
          netif_set_link_up(netif);
        }
      } else {
        if (netif_is_link_up(netif))
          netif_set_link_down(netif);

        if (active_network_interface == interface) {
          active_network_interface = NETWORK_INTERFACE_NONE;
          network_status &= ~(NETWORK_STATUS_UP | NETWORK_STATUS_HAS_ADDR |
                              NETWORK_STATUS_TCP_CONNECTED);
        }

        if (active_network_interface == NETWORK_INTERFACE_NONE &&
            !fallback_requested) {
          fallback_requested = true;
          mcu_hw_wifi_auto_connect();
        }
      }

      vTaskDelay(pdMS_TO_TICKS(500));
    }

    network_link_task = NULL;
    vTaskDelete(NULL);
}

struct netif g_rtl8152_netif;

static err_t usbh_rtl8152_linkoutput(struct netif *netif, struct pbuf *p)
{
    int ret;
    (void)netif;

    usbh_lwip_eth_output_common(p, usbh_rtl8152_get_eth_txbuf());
    ret = usbh_rtl8152_eth_output(p->tot_len);
    if (ret < 0) {
        return ERR_BUF;
    } else {
        return ERR_OK;
    }
}

void usbh_rtl8152_eth_input(uint8_t *buf, uint32_t buflen)
{
    usbh_lwip_eth_input_common(&g_rtl8152_netif, buf, buflen);
}

static err_t usbh_rtl8152_if_init(struct netif *netif)
{
    LWIP_ASSERT("netif != NULL", (netif != NULL));

    netif->mtu = 1500;
    netif->flags = NETIF_FLAG_BROADCAST | NETIF_FLAG_ETHARP | NETIF_FLAG_UP;
    netif->state = NULL;
    netif->name[0] = 'E';
    netif->name[1] = 'X';
    netif->output = etharp_output;
    netif->linkoutput = usbh_rtl8152_linkoutput;
    return ERR_OK;
}

void usbh_rtl8152_run(struct usbh_rtl8152 *rtl8152_class)
{
    struct netif *netif = &g_rtl8152_netif;

  if (active_network_netif != NULL ||
      active_network_interface != NETWORK_INTERFACE_NONE) {
    debugf("Ignoring RTL8152 since another network interface is active");
    return;
  }

    netif->hwaddr_len = 6;
    memcpy(netif->hwaddr, rtl8152_class->mac, 6);

    IP4_ADDR(&g_ipaddr, 0, 0, 0, 0);
    IP4_ADDR(&g_netmask, 0, 0, 0, 0);
    IP4_ADDR(&g_gateway, 0, 0, 0, 0);

    network_status |= NETWORK_STATUS_TCPIP_INIT;

    netif = netif_add(netif, &g_ipaddr, &g_netmask, &g_gateway, NULL, usbh_rtl8152_if_init, tcpip_input);
    active_network_interface = NETWORK_INTERFACE_RTL8152;
    active_usb_network_interface = NETWORK_INTERFACE_RTL8152;
    active_network_netif = netif;
    netif_set_link_callback(netif, usbh_lwip_netif_link_callback);
    netif_set_status_callback(netif, usbh_lwip_netif_status_callback);
    while (!netif_is_up(netif)) {
    }

    dhcp_handle = xTimerCreate("dhcp", pdMS_TO_TICKS(200), pdTRUE, netif, dhcp_timeout);
    if (dhcp_handle == NULL) {
        debugf("timer creation failed!");
        while (1) {
        }
    }

    xTaskCreate(usbh_rtl8152_rx_thread, "usbh_rtl8152_rx", USB_ETH_RX_TASK_STACK_SIZE, NULL,
                CONFIG_USBHOST_PSC_PRIO + 1, NULL);
    active_rtl8152 = rtl8152_class;
    xTaskCreate(network_link_monitor, "net link", NETWORK_LINK_TASK_STACK_SIZE, netif,
            CONFIG_USBHOST_PSC_PRIO + 1, &network_link_task);
    sntp_enable_dhcp_servers();
    if (network_uses_dhcp()) {
      dhcp_start(netif);
      xTimerStart(dhcp_handle, 0);
    }
}

void usbh_rtl8152_stop(struct usbh_rtl8152 *rtl8152_class)
{
    struct netif *netif = &g_rtl8152_netif;
    (void)rtl8152_class;

  if (active_network_netif != netif) return;

    if (network_link_task) {
        vTaskDelete(network_link_task);
        network_link_task = NULL;
    }

    if (network_uses_dhcp()) {
      dhcp_stop(netif);
      dhcp_cleanup(netif);
    }
    if (dhcp_handle) {
        xTimerDelete(dhcp_handle, 0);
        dhcp_handle = NULL;
    }
    netif_set_down(netif);
    netif_remove(netif);
    active_network_netif = NULL;
    active_usb_network_interface = NETWORK_INTERFACE_NONE;
    if (active_network_interface == NETWORK_INTERFACE_RTL8152)
      active_network_interface = NETWORK_INTERFACE_NONE;
    active_rtl8152 = NULL;
    if (active_network_interface != NETWORK_INTERFACE_WIFI)
      network_status &= ~(NETWORK_STATUS_UP | NETWORK_STATUS_HAS_ADDR | NETWORK_STATUS_TCP_CONNECTED);
}

struct netif g_asix_netif;

static err_t usbh_asix_linkoutput(struct netif *netif, struct pbuf *p)
{
    int ret;
    (void)netif;

    usbh_lwip_eth_output_common(p, usbh_asix_get_eth_txbuf());
    ret = usbh_asix_eth_output(p->tot_len);
    if (ret < 0) {
        return ERR_BUF;
    } else {
        return ERR_OK;
    }
}

void usbh_asix_eth_input(uint8_t *buf, uint32_t buflen)
{
    usbh_lwip_eth_input_common(&g_asix_netif, buf, buflen);
}

static err_t usbh_asix_if_init(struct netif *netif)
{
    LWIP_ASSERT("netif != NULL", (netif != NULL));

    netif->mtu = 1500;
    netif->flags = NETIF_FLAG_BROADCAST | NETIF_FLAG_ETHARP | NETIF_FLAG_UP;
    netif->state = NULL;
    netif->name[0] = 'E';
    netif->name[1] = 'X';
    netif->output = etharp_output;
    netif->linkoutput = usbh_asix_linkoutput;
    return ERR_OK;
}

void usbh_asix_run(struct usbh_asix *asix_class)
{
    struct netif *netif = &g_asix_netif;

  if (active_network_netif != NULL ||
      active_network_interface != NETWORK_INTERFACE_NONE) {
    debugf("Ignoring ASIX since another network interface is active");
    return;
  }

    netif->hwaddr_len = 6;
    memcpy(netif->hwaddr, asix_class->mac, 6);

    IP4_ADDR(&g_ipaddr, 0, 0, 0, 0);
    IP4_ADDR(&g_netmask, 0, 0, 0, 0);
    IP4_ADDR(&g_gateway, 0, 0, 0, 0);

    network_status |= NETWORK_STATUS_TCPIP_INIT;

    netif = netif_add(netif, &g_ipaddr, &g_netmask, &g_gateway, NULL, usbh_asix_if_init, tcpip_input);
    active_network_interface = NETWORK_INTERFACE_ASIX;
    active_usb_network_interface = NETWORK_INTERFACE_ASIX;
    active_network_netif = netif;
    netif_set_link_callback(netif, usbh_lwip_netif_link_callback);
    netif_set_status_callback(netif, usbh_lwip_netif_status_callback);
    while (!netif_is_up(netif)) {
    }

    dhcp_handle = xTimerCreate("dhcp", pdMS_TO_TICKS(200), pdTRUE, netif, dhcp_timeout);
    if (dhcp_handle == NULL) {
        debugf("timer creation failed!");
        while (1) {
        }
    }

    xTaskCreate(usbh_asix_rx_thread, "usbh_asix_rx", USB_ETH_RX_TASK_STACK_SIZE, NULL,
                CONFIG_USBHOST_PSC_PRIO + 1, NULL);
    active_asix = asix_class;
    xTaskCreate(network_link_monitor, "net link", NETWORK_LINK_TASK_STACK_SIZE, netif,
            CONFIG_USBHOST_PSC_PRIO + 1, &network_link_task);
    sntp_enable_dhcp_servers();
    if (network_uses_dhcp()) {
      dhcp_start(netif);
      xTimerStart(dhcp_handle, 0);
    }
}

void usbh_asix_stop(struct usbh_asix *asix_class)
{
    struct netif *netif = &g_asix_netif;
    (void)asix_class;

  if (active_network_netif != netif) return;

    if (network_link_task) {
        vTaskDelete(network_link_task);
        network_link_task = NULL;
    }

    if (network_uses_dhcp()) {
      dhcp_stop(netif);
      dhcp_cleanup(netif);
    }
    if (dhcp_handle) {
        xTimerDelete(dhcp_handle, 0);
        dhcp_handle = NULL;
    }
    netif_set_down(netif);
    netif_remove(netif);
    active_network_netif = NULL;
    active_usb_network_interface = NETWORK_INTERFACE_NONE;
    if (active_network_interface == NETWORK_INTERFACE_ASIX)
      active_network_interface = NETWORK_INTERFACE_NONE;
    active_asix = NULL;
    if (active_network_interface != NETWORK_INTERFACE_WIFI)
      network_status &= ~(NETWORK_STATUS_UP | NETWORK_STATUS_HAS_ADDR | NETWORK_STATUS_TCP_CONNECTED);
}

#include "usbd_core.h"
#include "ring_buffer.h"
#include "mpsse_transport.h"
#include "usbd_ftdi.h"
#include "mpsse_jtag_gpio.h"

extern void usb_descriptors_init(uint8_t busid);

static StaticSemaphore_t usb_configured_storage;
static SemaphoreHandle_t usb_configured_sem;

#define MPSSE_USB_MPS 64
extern Ring_Buffer_Type jtag_tx_rb;
extern void jtag_ringbuffer_init(void);
extern void jtag_process(void);

static USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX uint8_t mpsse_out[MPSSE_USB_MPS];
static USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX uint8_t mpsse_in[MPSSE_USB_MPS];
static volatile bool mpsse_configured;
static volatile bool mpsse_out_armed;
static volatile bool mpsse_in_busy;
static uint64_t mpsse_last_send;

static void mpsse_out_cb(uint8_t busid, uint8_t ep, uint32_t length);
static void mpsse_in_cb(uint8_t busid, uint8_t ep, uint32_t length);

/* FTDI channel B is a dummy UART: data is discarded, only status is reported */
static USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX uint8_t uart_out[MPSSE_USB_MPS];
static USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX uint8_t uart_in[2];
static volatile bool uart_in_busy;
static uint64_t uart_last_send;

static void uart_out_cb(uint8_t busid, uint8_t ep, uint32_t length);
static void uart_in_cb(uint8_t busid, uint8_t ep, uint32_t length);

static struct usbd_endpoint mpsse_endpoints[] = {
    { .ep_addr = JTAG_OUT_EP, .ep_cb = mpsse_out_cb },
    { .ep_addr = JTAG_IN_EP, .ep_cb = mpsse_in_cb },
    { .ep_addr = UART_OUT_EP, .ep_cb = uart_out_cb },
    { .ep_addr = UART_IN_EP, .ep_cb = uart_in_cb },
};
static struct usbd_interface mpsse_interfaces[2];

static void mpsse_check_usb(int result)
{
    if (result < 0) {
        usb_debugf("MPSSE USB transfer failed");
    }
}

void bl616_jtag_rearm(void)
{
    if (mpsse_configured && !mpsse_out_armed) {
        mpsse_out_armed = true;
        mpsse_check_usb(usbd_ep_start_read(0, JTAG_OUT_EP, mpsse_out, sizeof(mpsse_out)));
    }
}

static void mpsse_out_cb(uint8_t busid, uint8_t ep, uint32_t length)
{
    (void)busid;
    (void)ep;
    mpsse_out_armed = false;
    bl616_jtag_receive(mpsse_out, length);
}

static void mpsse_in_cb(uint8_t busid, uint8_t ep, uint32_t length)
{
    (void)busid;
    (void)ep;
    (void)length;
    mpsse_in_busy = false;
}

static void mpsse_send_in(void)
{
    uint64_t now = bflb_mtimer_get_time_ms();
    uintptr_t flags = bflb_irq_save();
    if (!mpsse_configured || mpsse_in_busy ||
        (Ring_Buffer_Get_Length(&jtag_tx_rb) == 0 && now - mpsse_last_send < 1)) {
        bflb_irq_restore(flags);
        return;
    }
    mpsse_in[0] = 0x31;
    mpsse_in[1] = 0x60;
    uint32_t length = 2 + Ring_Buffer_Read(&jtag_tx_rb, mpsse_in + 2, MPSSE_USB_MPS - 2);
    mpsse_in_busy = true;
    mpsse_last_send = now;
    mpsse_check_usb(usbd_ep_start_write(0, JTAG_IN_EP, mpsse_in, length));
    bflb_irq_restore(flags);
}

static void uart_rearm(void)
{
    mpsse_check_usb(usbd_ep_start_read(0, UART_OUT_EP, uart_out, sizeof(uart_out)));
}

static void uart_out_cb(uint8_t busid, uint8_t ep, uint32_t length)
{
    (void)busid;
    (void)ep;
    (void)length;
    uart_rearm();
}

static void uart_in_cb(uint8_t busid, uint8_t ep, uint32_t length)
{
    (void)busid;
    (void)ep;
    (void)length;
    uart_in_busy = false;
}

static void uart_send_status(void)
{
    uint64_t now = bflb_mtimer_get_time_ms();
    uintptr_t flags = bflb_irq_save();
    if (mpsse_configured && !uart_in_busy && now - uart_last_send >= 16) {
        uart_in[0] = 0x31;
        uart_in[1] = 0x60;
        uart_in_busy = true;
        uart_last_send = now;
        mpsse_check_usb(usbd_ep_start_write(0, UART_IN_EP, uart_in, sizeof(uart_in)));
    }
    bflb_irq_restore(flags);
}

void uart1_purge(uint8_t request)
{
    (void)request;
}

static void usbd_event_handler(uint8_t busid, uint8_t event)
{
    (void)busid;
    switch (event) {
    case USBD_EVENT_RESET:
        mpsse_configured = false;
        mpsse_out_armed = false;
        mpsse_in_busy = false;
        uart_in_busy = false;
        jtag_mpsse_reset();
        break;
    case USBD_EVENT_CONFIGURED: {
        BaseType_t higher_priority_task_woken = pdFALSE;
        mpsse_configured = true;
        bl616_jtag_rearm();
        uart_rearm();
        xSemaphoreGiveFromISR(usb_configured_sem, &higher_priority_task_woken);
        portYIELD_FROM_ISR(higher_priority_task_woken);
        break;
    }
    default:
        break;
    }
}

void usb_jtag_programmer(void)
{
    struct bflb_device_s *usb_device_dev = bflb_device_get_by_name(BFLB_NAME_USB_V2);
    if (!usb_device_dev) {
        usb_debugf("usb device not found");
        return;
    }

    usb_configured_sem = xSemaphoreCreateBinaryStatic(&usb_configured_storage);
    if (!usb_configured_sem) {
        usb_debugf("usb configuration semaphore creation failed");
        return;
    }
    usb_descriptors_init(0);
    jtag_ringbuffer_init();
    jtag_gpio_init();
    usbd_ftdi_add_interface(0, &mpsse_interfaces[0]);
    usbd_ftdi_add_interface(0, &mpsse_interfaces[1]);
    for (unsigned i = 0; i < sizeof(mpsse_endpoints) / sizeof(mpsse_endpoints[0]); i++) {
        usbd_add_endpoint(0, &mpsse_endpoints[i]);
    }

    if (usbd_initialize(0, usb_device_dev->reg_base, usbd_event_handler) != 0) {
        usb_debugf("usb device initialization failed");
        usbd_deinitialize(0);
        jtag_gpio_deinit();
#if defined(MINI20K_BL618)
        bflb_gpio_reset(gpio, PIN_USBSEL);
#endif
        return;
    }

    if (xSemaphoreTake(usb_configured_sem, pdMS_TO_TICKS(1000)) != pdTRUE) {
        bflb_irq_disable(usb_device_dev->irq_num);
        if (xSemaphoreTake(usb_configured_sem, 0) != pdTRUE) {
            usbd_deinitialize(0);
            jtag_gpio_deinit();
#if defined(MINI20K_BL618)
            bflb_gpio_reset(gpio, PIN_USBSEL);
#endif
#ifdef PIN_LED
            set_led(PIN_LED,0); // LED off
#endif
            return;
        }
        bflb_irq_enable(usb_device_dev->irq_num);
    }

#ifdef PIN_LED
    set_led(PIN_LED,1); // LED on
#endif
    while (1) {
        jtag_process();
        mpsse_send_in();
        uart_send_status();
        taskYIELD();
    }
 }

// BL616 MPU pin mapping
//
// GPIO | M0S Dock | Nano20K     | Nano20K v3923 | Console60K    | Mega138K Pro | Mega60K  |Primer25K| BL618 M
// -----+----------+-------------+---------------+---------------+--------------+----------+---------+--------
//    0 | TMS      | CSN         | CSN           | TMS/CSN       | TMS/CSN      | TMS/CSN  | TMS/CSN | UP
//    1 | TCK      | SCK         | SCK           | TCK/SCK       | TCK/SCK      | TCK/SCK  | TCK/SCK | DOWN
//    2 | BOOT     | MISO/BOOT   | BOOT          | TDO/MISO/BOOT | TDO/MISO/BOOT|TDO/MISO/B|TDO/MISO/B|BOOT/SELECT
//    3 | TDI      | MOSI        | -             | TDI/MOSI      | TDI/MOSI     | TDI/MOSI | TDI/MOSI|-
//    4 | -        | -           | -             | -             | -            | -        | -       |PSRAM
//    5 | -        | -           | -             | -             | -            | -        | -       |PSRAM
//    6 | -        | -           | -             | -             | -            | -        | -       |PSRAM
//    7 | -        | -           | -             | -             | -            | -        | -       |PSRAM
//    8 | -        | -           | -             | -             | -            | -        | -       |PSRAM
//    9 | -        | -           | -             | -             | -            | -        | -       |PSRAM
//   10 | MISO     | TCK         | TCK           | -             | JTAGSEL      | -        | SPI IRQn|SDIO_D1
//   11 | MOSI     | UART TX     | UART TX       | -             | SPI IRQn     | -        | JTAGSEL |SDIO_D0
//   12 | CSN      | TDI         | TDI           | -             | -            | -        |UART TX(S3)|SDIO_CLK
//   13 | SCK      | SPI IRQn    | SPI IRQn      | -             | -            | -        | -       |SDIO_CMD
//   14 | SPI IRQn | TDO         | TDO           | -             | -            | -        | -       |SDIO_D3
//   15 | -        | -           | -             | -             | -            | -        | -       |SDIO_D2
//   16 | -        | TMS         | TMS           | TF_SDIO_SEL   | -            | PWR_KEY  | -       |TMS
//   17 | -        | -           | -             | -             | -            | ModeSel  | -       |TCK
//   18 | -        | -           | -             | -             | -            | -        | -       |TDO
//   19 | -        | -           | -             | -             | -            | -        | -       |TDI
//   20 | TDO      | UART RX     | UART RX       | -             | LED6         | UART RX  | LED6    |SD_DET
//   21 | UART TX  | SDA         | SDA           | USB-C SBU1    | -            | I2C SDA  | -       |UART TX
//   22 | UART RX  | SCL         | SCL           | UART RX       | UART RX      | UART TX  | UART RX |UART RX
//   23 | -        | -           | -             | -             | -            | -        | -       |nCFG
//   24 | -        | -           | -             | -             | -            | -        | -       |LED
//   25 | -        | -           | -             | -             | -            | -        | -       |SPARE
//   26 | -        | -           | -             | -             | -            | -        | -       |USB_SEL
//   27 | LED1     | -           | MOSI          | SPI IRQn      | SDA          | SPI IRQn | -       |SPI IRQn
//   28 | LED2     | -           | -             | JTAGSEL       | UART TX      | JTAGSEL  | -       |CSN
//   29 | nCFG     | -           | -             | DDC DAT       | -            | SDA PLL  | -       |SCK
//   30 | -        | -           | MISO          | UART TX       | -            | SCL PLL  | -       |MISO
//   31 | N/A      | N/A         | N/A           | N/A           | N/A          | N/A      | N/A     |MOSI
//   32 | N/A      | N/A         | N/A           | N/A           | N/A          | N/A      | N/A     |(SCL)
//   33 | N/A      | N/A         | N/A           | N/A           | N/A          | N/A      | N/A     |(SDA)
//   34 | N/A      | N/A         | N/A           | N/A           | N/A          | N/A      | N/A     |-
//
// Notes:
// - GPIO 13 (NANO20K) and GPIO 10/11/27 (Tang boards) are the default UART pins
//   of the board and are re-used as SPI IRQn / JTAGSEL, the UART is crossed.
// - TANG_PRIMER25K GPIO 12 is accessible at button S3, capacitor C22 needs to
//   be removed.
// - CONSOLE60K GPIO 29/30 are the default TWI/DDC pins (FPGA L13/M13).
// - MEGA138KPRO GPIO 27/28 are the default PLL1_TWI pins (FPGA K26/K25).
