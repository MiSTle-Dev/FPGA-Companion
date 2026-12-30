#include "mpsse_jtag_gpio.h"
#include "bflb_gpio.h"

void bl616_jtag_gpio_set(uint8_t value, uint8_t direction)
{
    const uint8_t pins[] = {
        mpsse_jtag_tck_pin(),
        mpsse_jtag_tdi_pin(),
        mpsse_jtag_tdo_pin(),
        mpsse_jtag_tms_pin()
    };
    struct bflb_device_s *gpio = bflb_device_get_by_name("gpio");
    if (gpio == NULL) {
        __builtin_trap();
    }

    for (unsigned i = 0; i < sizeof(pins) / sizeof(pins[0]); i++) {
        uint32_t mode = GPIO_INPUT | GPIO_FLOAT | GPIO_SMT_EN | GPIO_DRV_3;
        if (!(direction & (1U << i))) {
            bflb_gpio_init(gpio, pins[i], mode);
        }
        if (value & (1U << i)) {
            bflb_gpio_set(gpio, pins[i]);
        } else {
            bflb_gpio_reset(gpio, pins[i]);
        }
        if (direction & (1U << i)) {
            bflb_gpio_init(gpio, pins[i], mode | GPIO_OUTPUT);
            if (value & (1U << i)) {
                bflb_gpio_set(gpio, pins[i]);
            } else {
                bflb_gpio_reset(gpio, pins[i]);
            }
        }
    }
}

void bl616_jtag_gpio_init(void)
{
    bl616_jtag_gpio_set(0, 0x0b);
}

void jtag_gpio_deinit(void)
{
    bl616_jtag_gpio_set(0, 0);
}
