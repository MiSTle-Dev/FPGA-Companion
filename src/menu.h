#ifndef MENU_H
#define MENU_H

#include "osd.h"
#include "sdc.h"

#define MENU_EVENT_NONE          0  // just redraws the menu
#define MENU_EVENT_INIT          1  // init event for custom dialogs

#define MENU_EVENT_UP            2  // key events
#define MENU_EVENT_DOWN          3
#define MENU_EVENT_LEFT          4
#define MENU_EVENT_RIGHT         5
#define MENU_EVENT_SELECT        6
#define MENU_EVENT_PGUP          7
#define MENU_EVENT_PGDOWN        8
#define MENU_EVENT_BACK          9
#define MENU_EVENT_KEY_RELEASE  10 

#define MENU_EVENT_TOGGLE       11
#define MENU_EVENT_ROCKER       12  // rocker clicked while OSD was invisible

// The system menu may want to deal with
// the USB mass storage once it's mounted
#define MENU_EVENT_USB_MOUNTED  13
#define MENU_EVENT_USB_UMOUNTED 14

#define MENU_EVENT_SYSTEM       15

#define MENU_EVENT_BLUETOOTH_CONNECTED  16
#define MENU_EVENT_BLUETOOTH_DISCONNECTED  17
#define MENU_EVENT_BLUETOOTH_SCAN  18
#define MENU_EVENT_BLUETOOTH_PIN_CODE_REQUEST 19
#define MENU_EVENT_NETWORK_GOT_IP       20
#define MENU_EVENT_NETWORK_DISCONNECTED 21

#define MENU_EVENT_KEY_LATIN1    256  // 256..511

typedef struct menu_variable {
  char id;
  int value;
  struct menu_variable *next;
} menu_variable_t;

extern TaskHandle_t menu_handle;

void menu_init(void);
menu_variable_t *menu_get_variables(void);
const char *menu_cfgsel_save_name(const char *file);
void menu_set_value(unsigned char id, int8_t value);
void menu_do(int);
void menu_notify(unsigned long msg);
void menu_notify_ip(const char *ipaddr);
void menu_notify_network_disconnected(void);
void menu_joystick_state(unsigned char state);
void menu_button_state(unsigned char state);
void menu_run_current_image_action(void);
void menu_draw_dialog(const char *title, const char *msg);

#endif // MENU_H
