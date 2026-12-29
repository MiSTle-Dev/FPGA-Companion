#ifndef _USBD_FTDI_H
#define _USBD_FTDI_H

#define JTAG_IN_EP 0x81
#define JTAG_OUT_EP 0x02
#define UART_IN_EP 0x83
#define UART_OUT_EP 0x04

void usbd_ftdi_add_interface(uint8_t busid, struct usbd_interface *intf);
void jtag_mpsse_reset(void);
void uart1_purge(uint8_t request);

void usbd_ftdi_set_line_coding(uint32_t baudrate, uint8_t databits, uint8_t parity, uint8_t stopbits);
void usbd_ftdi_set_dtr(bool dtr);
void usbd_ftdi_set_rts(bool rts);
#endif /* USB_FTDI_H_ */
