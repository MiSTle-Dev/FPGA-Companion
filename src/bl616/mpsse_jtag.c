
#include "bflb_gpio.h"
#include "bflb_clock.h"
#include "bflb_irq.h"
#include "hardware/glb_reg.h"
#include "mpsse_jtag_gpio.h"
#include "mpsse_transport.h"
#include "usbd_core.h"
#include "usbd_ftdi.h"
#include "ring_buffer.h"

#define TMS_PIN mpsse_jtag_tms_pin()
#define TCK_PIN mpsse_jtag_tck_pin()
#define TDI_PIN mpsse_jtag_tdi_pin()
#define TDO_PIN mpsse_jtag_tdo_pin()

#define JTAG_PIO_BASE (GLB_BASE + GLB_GPIO_CFG128_OFFSET)
#define JTAG_INPUT (*(volatile uint32_t *)JTAG_PIO_BASE)

#ifdef MPSSE_HOST_TEST
extern void mpsse_test_gpio_set(uint32_t mask);
extern void mpsse_test_gpio_clear(uint32_t mask);
#define JTAG_SET(mask) mpsse_test_gpio_set(mask)
#define JTAG_CLEAR(mask) mpsse_test_gpio_clear(mask)
#else
#define JTAG_SET(mask) (*(volatile uint32_t *)(GLB_BASE + GLB_GPIO_CFG138_OFFSET) = (mask))
#define JTAG_CLEAR(mask) (*(volatile uint32_t *)(GLB_BASE + GLB_GPIO_CFG140_OFFSET) = (mask))
#endif

static inline void jtag_set_pin(uint32_t mask, bool high)
{
    if (high) {
        JTAG_SET(mask);
    } else {
        JTAG_CLEAR(mask);
    }
}

#define MPSSE_IDLE              0
#define MPSSE_RCV_LENGTH_L      1
#define MPSSE_RCV_LENGTH_H      2
#define MPSSE_TRANSMIT_BYTE     3
#define MPSSE_RCV_LENGTH        4
#define MPSSE_TRANSMIT_BIT      5
#define MPSSE_ERROR             6
#define MPSSE_TRANSMIT_BIT_MSB  7
#define MPSSE_TMS_OUT           8
#define MPSSE_TRANSMIT_BYTE_MSB 11
#define MPSSE_READ_BYTE         12
#define MPSSE_READ_BIT          13
#define MPSSE_PARAM_1           14
#define MPSSE_PARAM_2           15

#define JTAG_TX_BUFFER_SIZE (1 * 1024)
#define JTAG_RX_BUFFER_SIZE 64
#define JTAG_USB_MAX_PACKET_SIZE (64)

uint8_t jtag_tx_buffer[JTAG_TX_BUFFER_SIZE] __attribute__((section(".tcm_data")));
Ring_Buffer_Type jtag_tx_rb;

uint8_t jtag_rx_buffer[JTAG_RX_BUFFER_SIZE] __attribute__((section(".tcm_data")));
static volatile uint32_t jtag_rx_len = 0;
static volatile uint32_t jtag_rx_pos __attribute__((section(".tcm_data")));

static uint32_t mpsse_longlen __attribute__((section(".tcm_data"))) = 0;
static uint32_t mpsse_shortlen __attribute__((section(".tcm_data"))) = 0;
static uint32_t mpsse_status __attribute__((section(".tcm_data"))) = MPSSE_IDLE;
static uint32_t jtag_cmd __attribute__((section(".tcm_data"))) = 0;
static uint32_t mpsse_cpu_hz;
static uint32_t mpsse_clock_hz = 12000000;
static uint16_t mpsse_divisor;
static uint8_t mpsse_param;
static uint32_t mpsse_half_period_cycles;
static uint32_t mpsse_max_shifts;
static volatile uint32_t jtag_received_flag __attribute__((section(".tcm_data"))) = false;

#ifdef MPSSE_HOST_TEST
extern uint32_t mpsse_test_cycle(void);
#define mpsse_cycle() mpsse_test_cycle()
#else
static inline uint32_t mpsse_cycle(void)
{
    uint32_t cycle;
    __asm__ volatile("csrr %0, mcycle" : "=r"(cycle));
    return cycle;
}
#endif

static inline void mpsse_clock_delay(void)
{
    uint32_t start = mpsse_cycle();
    while ((uint32_t)(mpsse_cycle() - start) < mpsse_half_period_cycles) {
    }
}

static void mpsse_update_clock(void)
{
    uint64_t cycles = (uint64_t)mpsse_cpu_hz * ((uint32_t)mpsse_divisor + 1U);
    mpsse_half_period_cycles = (uint32_t)((cycles + mpsse_clock_hz - 1U) / mpsse_clock_hz);
    /* Yield between shifts to keep USB service responsive at low TCK rates. */
    uint64_t byte_cycles = (uint64_t)mpsse_half_period_cycles * 16U * 1000U;
    mpsse_max_shifts = (uint32_t)(mpsse_cpu_hz / byte_cycles);
    if (mpsse_max_shifts == 0) {
        mpsse_max_shifts = 1;
    } else if (mpsse_max_shifts > 16) {
        mpsse_max_shifts = 16;
    }
}

static void rb_lock(void)
{
    //disable_irq(); //no need disable irq as it is already disable in big loop
}

static void rb_unlock(void)
{
    //enable_irq();
}

static void jtag_write(uint8_t data)
{
    if (Ring_Buffer_Write_Byte(&jtag_tx_rb, data) != 1) {
        __builtin_trap();
    }
}

void jtag_ringbuffer_init(void)
{
    memset(jtag_tx_buffer, 0, JTAG_TX_BUFFER_SIZE);
    /* init ring_buffer */
    Ring_Buffer_Init(&jtag_tx_rb, jtag_tx_buffer, JTAG_TX_BUFFER_SIZE, rb_lock, rb_unlock);
}

void jtag_mpsse_reset(void)
{
    Ring_Buffer_Reset(&jtag_tx_rb);
    jtag_rx_len = 0;
    jtag_rx_pos = 0;
    jtag_received_flag = false;
    mpsse_longlen = 0;
    mpsse_shortlen = 0;
    mpsse_status = MPSSE_IDLE;
    jtag_cmd = 0;
    mpsse_clock_hz = 12000000;
    mpsse_divisor = 0;
    mpsse_param = 0;
    mpsse_update_clock();
    bl616_jtag_rearm();
}

static uint8_t mpsse_read_bits(volatile uint32_t *pio, uint32_t bits)
{
    uint8_t result = 0;
    for (uint32_t i = 0; i < bits; i++) {
        JTAG_CLEAR(1U << TCK_PIN);
        mpsse_clock_delay();
        JTAG_SET(1U << TCK_PIN);
        bool sample = !(jtag_cmd & 0x04) && (pio[0] & (1U << TDO_PIN));
        mpsse_clock_delay();
        JTAG_CLEAR(1U << TCK_PIN);
        if (jtag_cmd & 0x04) {
            sample = (pio[0] & (1U << TDO_PIN)) != 0;
        }
        if (jtag_cmd & 0x08) {
            result = (result >> 1) | (sample ? 0x80 : 0);
        } else {
            result = (result << 1) | (sample ? 1 : 0);
        }
    }
    return result;
}

void jtag_gpio_init(void)
{
    mpsse_cpu_hz = bflb_clk_get_system_clock(BFLB_SYSTEM_CPU_CLK);
    if (mpsse_cpu_hz == 0) {
        __builtin_trap();
    }
    mpsse_update_clock();
    bl616_jtag_gpio_init();

    JTAG_CLEAR((1U << TMS_PIN) | (1U << TDI_PIN) | (1U << TCK_PIN));
}


void bl616_jtag_receive(const uint8_t *packet, uint32_t chunk)
{
    if (chunk > JTAG_USB_MAX_PACKET_SIZE || jtag_received_flag) {
        __builtin_trap();
    }
    if (chunk == 0) {
        bl616_jtag_rearm();
        return;
    }
    memcpy(jtag_rx_buffer, packet, chunk);
    jtag_rx_len = chunk;
    jtag_rx_pos = 0;
    jtag_received_flag = true;
}


ATTR_CLOCK_SECTION void jtag_process(void)
{
    uint32_t usb_tx_data = 0;
    uint32_t data = 0;
    unsigned shift_count = 0;
    volatile uint32_t *pio = (volatile uint32_t *)JTAG_PIO_BASE;

    if (!jtag_received_flag) {
        return;
    }
    uintptr_t irq_flags = bflb_irq_save();
    //if (jtag_received_flag)
    {
process_next_mpsse_byte:
        if (Ring_Buffer_Get_Empty_Length(&jtag_tx_rb) == 0) {
            goto process_done;
        }
        switch (mpsse_status) {
            case MPSSE_IDLE:
                jtag_cmd = jtag_rx_buffer[jtag_rx_pos];

                //MSG("cmd:0x%02x\r\n",jtag_cmd);

                switch (jtag_cmd) {
                    case 0x80:
                    case 0x82:
                    case 0x86:
                        mpsse_status = MPSSE_PARAM_1;
                        jtag_rx_pos++;
                        break;

                    case 0x81:
                        data = JTAG_INPUT;
                        usb_tx_data = ((data >> TCK_PIN) & 1U) |
                                      (((data >> TDI_PIN) & 1U) << 1) |
                                      (((data >> TDO_PIN) & 1U) << 2) |
                                      (((data >> TMS_PIN) & 1U) << 3);
                        jtag_write(usb_tx_data);
                        jtag_rx_pos++;
                        break;

                    case 0x83:
                        usb_tx_data = 0;
                        jtag_write(usb_tx_data);
                        jtag_rx_pos++;
                        break;

                    case 0x84:
                    case 0x85: /* Loopback */
                        jtag_rx_pos++;
                        break;

                    case 0x8a: /* Disable clock divide by 5 */
                    case 0x8b: /* Enable clock divide by 5 */
                        mpsse_clock_hz = (jtag_cmd == 0x8a) ? 60000000 : 12000000;
                        mpsse_update_clock();
                        jtag_rx_pos++;
                        break;

                    case 0x8c: /* Enable 3-phase clocking */
                    case 0x8d: /* Disable 3-phase clocking */
                    case 0x96: /* Enable adaptive clocking */
                    case 0x97: /* Disable adaptive clocking */
                        /*
                         * These FT2232H setup commands do not return data.
                         * Treating them as invalid leaves FA+opcode bytes in
                         * the IN FIFO and shifts the following JTAG response.
                         */
                        jtag_rx_pos++;
                        break;

                    case 0x87: /* 立刻刷新缓冲 */
                        jtag_rx_pos++;
                        break;

                    case 0x19:
                    case 0x1d:
                    case 0x39:
                    case 0x3d:
                    case 0x11:
                    case 0x15:
                    case 0x31:
                    case 0x35:
                    case 0x20:
                    case 0x24:
                    case 0x28:
                    case 0x2c:
                        mpsse_status = MPSSE_RCV_LENGTH_L;
                        jtag_rx_pos++;
                        break;

                    case 0x6b:
                    case 0x6f:
                    case 0x4b:
                    case 0x4f:
                    case 0x3b:
                    case 0x3f:
                    case 0x1b:
                    case 0x1f:
                    case 0x13:
                    case 0x17:
                    case 0x22:
                    case 0x26:
                    case 0x2a:
                    case 0x2e:
                        mpsse_status = MPSSE_RCV_LENGTH;
                        jtag_rx_pos++;
                        break;

                    default:
                        usb_tx_data = 0xFA;
                        jtag_write(usb_tx_data);
                        mpsse_status = MPSSE_ERROR;
                        break;
                }

                break;

            case MPSSE_RCV_LENGTH_L: /* 接收长度 */
                mpsse_longlen = jtag_rx_buffer[jtag_rx_pos];

                mpsse_status = MPSSE_RCV_LENGTH_H;
                jtag_rx_pos++;
                break;

            case MPSSE_RCV_LENGTH_H:
                mpsse_longlen |= (jtag_rx_buffer[jtag_rx_pos] << 8) & 0xff00;

                jtag_rx_pos++;
                if (!(jtag_cmd & 0x10)) {
                    mpsse_status = MPSSE_READ_BYTE;
                } else if (jtag_cmd == 0x11 || jtag_cmd == 0x31 || jtag_cmd == 0x15 || jtag_cmd == 0x35)
                {
                    mpsse_status = MPSSE_TRANSMIT_BYTE_MSB;
                } else {
                    mpsse_status = MPSSE_TRANSMIT_BYTE;
                }

                break;

            case MPSSE_TRANSMIT_BYTE:
                // __asm volatile("nop" ::: "memory");
                data = jtag_rx_buffer[jtag_rx_pos];
                usb_tx_data = 0;

                for (uint32_t i = 8; i; i--) {
                    JTAG_CLEAR(1U << TCK_PIN);
                    jtag_set_pin(1U << TDI_PIN, data & 0x01);

                    data >>= 1;
                    usb_tx_data >>= 1;

                    mpsse_clock_delay();
                    JTAG_SET(1U << TCK_PIN);
                    mpsse_clock_delay();
                    if (pio[0] & (1 << TDO_PIN)) {
                        usb_tx_data |= 0x80;
                    }
                }

                JTAG_CLEAR(1U << TCK_PIN);

                if (jtag_cmd == 0x39 || jtag_cmd == 0x3d) {
                    jtag_write(usb_tx_data);
                }

                if (mpsse_longlen == 0) {
                    mpsse_status = MPSSE_IDLE;
                }

                mpsse_longlen--;
                jtag_rx_pos++;
                shift_count++;
                // __asm volatile("nop" ::: "memory");
                break;

            case MPSSE_TRANSMIT_BYTE_MSB:
                data = jtag_rx_buffer[jtag_rx_pos];
                usb_tx_data = 0;
                for (uint32_t i = 8; i; i--) {
                    JTAG_CLEAR(1U << TCK_PIN);
                    jtag_set_pin(1U << TDI_PIN, data & 0x80);

                    data <<= 1;
                    usb_tx_data <<= 1;
                    mpsse_clock_delay();
                    JTAG_SET(1U << TCK_PIN);
                    mpsse_clock_delay();
                    if (pio[0] & (1 << TDO_PIN)) {
                        usb_tx_data |= 0x01;
                    }
                }

                JTAG_CLEAR(1U << TCK_PIN);

                if (jtag_cmd == 0x31 || jtag_cmd == 0x35) {
                    jtag_write(usb_tx_data);
                }

                if (mpsse_longlen == 0) {
                    mpsse_status = MPSSE_IDLE;
                }

                jtag_rx_pos++;
                mpsse_longlen--;
                shift_count++;
                break;

            case MPSSE_RCV_LENGTH:
                mpsse_shortlen = jtag_rx_buffer[jtag_rx_pos];

                if (!(jtag_cmd & 0x50)) {
                    mpsse_status = MPSSE_READ_BIT;
                } else if (jtag_cmd == 0x6b || jtag_cmd == 0x4b || jtag_cmd == 0x6f || jtag_cmd == 0x4f) {
                    mpsse_status = MPSSE_TMS_OUT;
                } else if (jtag_cmd == 0x13 || jtag_cmd == 0x17) {
                    mpsse_status = MPSSE_TRANSMIT_BIT_MSB;
                } else {
                    mpsse_status = MPSSE_TRANSMIT_BIT;
                }

                jtag_rx_pos++;
                break;

            case MPSSE_TRANSMIT_BIT:
                data = jtag_rx_buffer[jtag_rx_pos];

                usb_tx_data = 0;

                do {
                    JTAG_CLEAR(1U << TCK_PIN);
                    jtag_set_pin(1U << TDI_PIN, data & 0x01);

                    data >>= 1;
                    usb_tx_data >>= 1;

                    mpsse_clock_delay();
                    JTAG_SET(1U << TCK_PIN);

                    mpsse_clock_delay();

                    if (pio[0] & (1 << TDO_PIN)) {
                        usb_tx_data |= 0x80;
                    }
                } while ((mpsse_shortlen--) > 0);

                JTAG_CLEAR(1U << TCK_PIN);

                if (jtag_cmd == 0x3b || jtag_cmd == 0x3f) {
                    jtag_write(usb_tx_data);
                }

                mpsse_status = MPSSE_IDLE;
                jtag_rx_pos++;
                shift_count++;
                break;

            case MPSSE_TRANSMIT_BIT_MSB:
                data = jtag_rx_buffer[jtag_rx_pos];
                do {
                    JTAG_CLEAR(1U << TCK_PIN);
                    jtag_set_pin(1U << TDI_PIN, data & 0x80);

                    data <<= 1;
                    mpsse_clock_delay();
                    JTAG_SET(1U << TCK_PIN);
                    mpsse_clock_delay();
                } while ((mpsse_shortlen--) > 0);

                JTAG_CLEAR(1U << TCK_PIN);

                mpsse_status = MPSSE_IDLE;
                jtag_rx_pos++;
                shift_count++;
                break;

            case MPSSE_ERROR:
                usb_tx_data = jtag_rx_buffer[jtag_rx_pos];
                jtag_write(usb_tx_data);
                mpsse_status = MPSSE_IDLE;
                jtag_rx_pos++;

                break;

            case MPSSE_TMS_OUT:
                //__asm volatile ("nop":::"memory");
                data = jtag_rx_buffer[jtag_rx_pos];
                jtag_set_pin(1U << TDI_PIN, data & 0x80);

                usb_tx_data = 0;

                do {
                    JTAG_CLEAR(1U << TCK_PIN);

                    jtag_set_pin(1U << TMS_PIN, data & 0x01);

                    data >>= 1;
                    usb_tx_data >>= 1;

                    mpsse_clock_delay();
                    JTAG_SET(1U << TCK_PIN);

                    mpsse_clock_delay();

                    if (pio[0] & (1 << TDO_PIN)) {
                        usb_tx_data |= 0x80;
                    }
                } while ((mpsse_shortlen--) > 0);

                JTAG_CLEAR(1U << TCK_PIN);

                if (jtag_cmd == 0x6b || jtag_cmd == 0x6f) {
                    jtag_write(usb_tx_data);
                }

                mpsse_status = MPSSE_IDLE;
                jtag_rx_pos++;
                shift_count++;
                //__asm volatile ("nop":::"memory");
                break;

            case MPSSE_READ_BYTE:
                jtag_write(mpsse_read_bits(pio, 8));
                shift_count++;
                if (mpsse_longlen-- == 0) {
                    mpsse_status = MPSSE_IDLE;
                }
                break;

            case MPSSE_READ_BIT:
                jtag_write(mpsse_read_bits(pio, (mpsse_shortlen & 7U) + 1U));
                mpsse_status = MPSSE_IDLE;
                shift_count++;
                break;

            case MPSSE_PARAM_1:
                mpsse_param = jtag_rx_buffer[jtag_rx_pos];
                jtag_rx_pos++;
                mpsse_status = MPSSE_PARAM_2;
                break;

            case MPSSE_PARAM_2:
                data = jtag_rx_buffer[jtag_rx_pos];
                if (jtag_cmd == 0x80) {
                    bl616_jtag_gpio_set(mpsse_param, data);
                } else if (jtag_cmd == 0x86) {
                    mpsse_divisor = mpsse_param | (data << 8);
                    mpsse_update_clock();
                }
                mpsse_status = MPSSE_IDLE;
                jtag_rx_pos++;
                break;
            default:
                mpsse_status = MPSSE_IDLE;
                break;
        }

        if (shift_count < mpsse_max_shifts &&
            (jtag_rx_pos < jtag_rx_len || mpsse_status == MPSSE_READ_BYTE ||
             mpsse_status == MPSSE_READ_BIT)) {
            goto process_next_mpsse_byte;
        }
        if (jtag_rx_pos >= jtag_rx_len && mpsse_status != MPSSE_READ_BYTE &&
            mpsse_status != MPSSE_READ_BIT) {
            jtag_received_flag = false;
            jtag_rx_len = 0;
            bl616_jtag_rearm();
        }
process_done:
        ;
    }
    bflb_irq_restore(irq_flags);
}
