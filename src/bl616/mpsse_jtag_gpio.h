#ifndef BL616_JTAG_GPIO_H
#define BL616_JTAG_GPIO_H

#include <stdint.h>

void jtag_gpio_init(void);
void jtag_gpio_deinit(void);
void bl616_jtag_gpio_init(void);
void bl616_jtag_gpio_set(uint8_t value, uint8_t direction);
uint8_t mpsse_jtag_tms_pin(void);
uint8_t mpsse_jtag_tck_pin(void);
uint8_t mpsse_jtag_tdi_pin(void);
uint8_t mpsse_jtag_tdo_pin(void);

#endif
