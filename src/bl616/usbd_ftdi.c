#include "usbd_core.h"
#include "usbd_ftdi.h"

extern const uint16_t ftdi_eeprom_info[];
static uint8_t Latency_Timer1 = 0x0004;
static uint8_t Latency_Timer2 = 0x0004;
static uint8_t ftdi_modem_status[2] = {0x31, 0x60};

static void usbd_ftdi_reset(void)
{
	Latency_Timer1 = 0x0010;
	Latency_Timer2 = 0x0010;
}

/* Requests */
#define SIO_RESET_REQUEST             0x00 /* Reset the port */
#define SIO_SET_MODEM_CTRL_REQUEST    0x01 /* Set the modem control register */
#define SIO_SET_FLOW_CTRL_REQUEST     0x02 /* Set flow control register */
#define SIO_SET_BAUDRATE_REQUEST      0x03 /* Set baud rate */
#define SIO_SET_DATA_REQUEST          0x04 /* Set the data characteristics of the port */
#define SIO_POLL_MODEM_STATUS_REQUEST 0x05
#define SIO_SET_EVENT_CHAR_REQUEST    0x06
#define SIO_SET_ERROR_CHAR_REQUEST    0x07
#define SIO_SET_LATENCY_TIMER_REQUEST 0x09
#define SIO_GET_LATENCY_TIMER_REQUEST 0x0A
#define SIO_SET_BITMODE_REQUEST       0x0B
#define SIO_READ_EEPROM_REQUEST       0x90

#define FTDI_INTERFACE_JTAG 1
#define FTDI_INTERFACE_UART 2
#define SIO_RESET_SIO 0
#define SIO_RESET_PURGE_RX 1
#define SIO_RESET_PURGE_TX 2

#define SIO_SET_DTR_MASK 0x1
#define SIO_SET_DTR_HIGH ( 1 | ( SIO_SET_DTR_MASK  << 8))
#define SIO_SET_DTR_LOW  ( 0 | ( SIO_SET_DTR_MASK  << 8))
#define SIO_SET_RTS_MASK 0x2
#define SIO_SET_RTS_HIGH ( 2 | ( SIO_SET_RTS_MASK << 8 ))
#define SIO_SET_RTS_LOW ( 0 | ( SIO_SET_RTS_MASK << 8 ))

static bool ftdi_set_baudrate(uint32_t  itdf_divisor, uint32_t *actual_baudrate)
{
#define FTDI_USB_CLK 48000000
	int baudrate;
	uint8_t frac[] = {0, 8, 4, 2, 6, 10, 12, 14};
	int divisor = itdf_divisor & 0x3fff;
 	divisor <<= 4;
 	divisor |= frac[(itdf_divisor >> 14) & 0x07];

	if(itdf_divisor == 0x01)
	{
		baudrate = 2000000;
	}
	else if(itdf_divisor == 0x00)
	{
		baudrate = 3000000;
	}
	else
	{
		if (divisor == 0)
			return false;
		baudrate = FTDI_USB_CLK / divisor;
	}
	if(baudrate > 10000 && baudrate < 12000)
	{
		*actual_baudrate = (baudrate - 10000) * 10000;
	}
	else
		*actual_baudrate = baudrate;
	return true;
}

//static char datatmp[2]={0x32, 0x60};
static int ftdi_vendor_request_handler(uint8_t busid, struct usb_setup_packet *pSetup, uint8_t **data, uint32_t *len)
{
	(void)busid;
	static uint32_t actual_baudrate[2] = {1200, 115200};
	uint8_t interface = (uint8_t)pSetup->wIndex;
	uint8_t port = (interface >= FTDI_INTERFACE_JTAG &&
				interface <= FTDI_INTERFACE_UART) ? interface - 1 : 0xff;
	switch (pSetup->bRequest) 
	{
		case SIO_READ_EEPROM_REQUEST:
			*data = (uint8_t*)&ftdi_eeprom_info[(uint8_t)pSetup->wIndex];
			*len = 2;
			break;
		case SIO_RESET_REQUEST:
			if (interface == FTDI_INTERFACE_JTAG) {
				jtag_mpsse_reset();
			} else if (interface == FTDI_INTERFACE_UART &&
				   ((uint8_t)pSetup->wValue == SIO_RESET_SIO ||
					(uint8_t)pSetup->wValue == SIO_RESET_PURGE_RX ||
					(uint8_t)pSetup->wValue == SIO_RESET_PURGE_TX)) {
				uart1_purge((uint8_t)pSetup->wValue);
			}
			break;

		case SIO_SET_MODEM_CTRL_REQUEST:
			/* Channel A is MPSSE/JTAG; channel B requests do not affect it. */
			if (interface != FTDI_INTERFACE_UART) {
				break;
			}
			if(pSetup->wValue == SIO_SET_DTR_HIGH)
			{
				//USBD_LOG("DTR 1\r\n");
				usbd_ftdi_set_dtr(true);
			}
			else if(pSetup->wValue == SIO_SET_DTR_LOW)
			{
				//USBD_LOG("DTR 0\r\n");
				usbd_ftdi_set_dtr(false);
			}
			else if(pSetup->wValue == SIO_SET_RTS_HIGH)
			{
				//USBD_LOG("RTS 1\r\n");
				usbd_ftdi_set_rts(true);
			}
			else if(pSetup->wValue == SIO_SET_RTS_LOW)
			{
				//USBD_LOG("RTS 0\r\n");
				usbd_ftdi_set_rts(false);
			}			
			break;
		case SIO_SET_FLOW_CTRL_REQUEST:

			break;
		case SIO_SET_BAUDRATE_REQUEST://wValue，2个字节波特率
		{
			if (port == 0xff) {
				break;
			}
			uint8_t baudrate_high = (pSetup->wIndex >> 8);
			uint32_t baudrate;
			if (!ftdi_set_baudrate(pSetup->wValue | (baudrate_high << 16), &baudrate))
				return -1;
			if (interface == FTDI_INTERFACE_UART && (baudrate < 611 || baudrate > 12000000))
				return -1;
			actual_baudrate[port] = baudrate;
			if(interface == FTDI_INTERFACE_UART)
			{
				usbd_ftdi_set_line_coding(actual_baudrate[port], 8, 0, 0);
			}
			break;	
		}
		case SIO_SET_DATA_REQUEST:
		/**
		 * D0-D7 databits  BITS_7=7, BITS_8=8
		 * D8-D10 parity  NONE=0, ODD=1, EVEN=2, MARK=3, SPACE=4
		 * D11-D12 		STOP_BIT_1=0, STOP_BIT_15=1, STOP_BIT_2=2 
		 * D14  		BREAK_OFF=0, BREAK_ON=1
		 **/
			if(interface == FTDI_INTERFACE_UART && port != 0xff)
			{
				uint8_t bits = pSetup->wValue & 0xff;
				uint8_t parity = (pSetup->wValue >> 8) & 0x07;
				uint8_t stop = (pSetup->wValue >> 11) & 0x03;
				if (bits < 5 || bits > 8 || parity > 2 || stop > 2)
					return -1;
				usbd_ftdi_set_line_coding(actual_baudrate[port],
						(uint8_t)(pSetup->wValue & 0xff),
						(uint8_t)((pSetup->wValue >> 8) & 0x07),
						(uint8_t)((pSetup->wValue >> 11) & 0x03));
			}
			break;

		case SIO_POLL_MODEM_STATUS_REQUEST:
	/*     Poll modem status information

		This function allows the retrieve the two status bytes of the device.
		The device sends these bytes also as a header for each read access
		where they are discarded by ftdi_read_data(). The chip generates
		the two stripped status bytes in the absence of data every 40 ms.

		Layout of the first byte:
		- B0..B3 - must be 0
		- B4       Clear to send (CTS)
					0 = inactive
					1 = active
		- B5       Data set ready (DTS)
					0 = inactive
					1 = active
		- B6       Ring indicator (RI)
					0 = inactive
					1 = active
		- B7       Receive line signal detect (RLSD)
					0 = inactive
					1 = active

		Layout of the second byte:
		- B0       Data ready (DR)
		- B1       Overrun error (OE)
		- B2       Parity error (PE)
		- B3       Framing error (FE)
		- B4       Break interrupt (BI)
		- B5       Transmitter holding register (THRE)
		- B6       Transmitter empty (TEMT)
		- B7       Error in RCVR FIFO */		
				*data = ftdi_modem_status;
			*len = 2;
			break;		
		case SIO_SET_EVENT_CHAR_REQUEST:

			break;		
		case SIO_SET_ERROR_CHAR_REQUEST:

			break;		
		case SIO_SET_LATENCY_TIMER_REQUEST:
			if(interface == FTDI_INTERFACE_JTAG)
				Latency_Timer1 = (uint8_t)pSetup->wValue;
			else if(interface == FTDI_INTERFACE_UART)
				Latency_Timer2 = (uint8_t)pSetup->wValue;
			break;		
		case SIO_GET_LATENCY_TIMER_REQUEST:
			if(interface == FTDI_INTERFACE_JTAG)
				*data = &Latency_Timer1;
			else if(interface == FTDI_INTERFACE_UART)
				*data = &Latency_Timer2;
			else
				return -1;
			*len = 1;
			//USBD_LOG("get latency:%d,len:%d\r\n",Latency_Timer1,*len);
			break;							
		case SIO_SET_BITMODE_REQUEST:

			break;		
		default:
			USB_LOG_DBG("FTDI request 0x%x, value 0x%x\r\n",
				pSetup->bRequest, pSetup->wValue);
			return -1;
	}
	return 0;

}
static void ftdi_notify_handler(uint8_t busid, uint8_t event, void *arg)
{
	(void)busid;
	(void)arg;
	if (event == USBD_EVENT_RESET)
		usbd_ftdi_reset();
}

__attribute__((weak)) void usbd_ftdi_set_line_coding(uint32_t baudrate,uint8_t databits,uint8_t parity,uint8_t stopbits)
{
	(void)baudrate;
	(void)databits;
	(void)parity;
	(void)stopbits;
}
__attribute__((weak)) void usbd_ftdi_set_dtr(bool dtr)
{
	(void)dtr;
}
__attribute__((weak)) void usbd_ftdi_set_rts(bool rts)
{
	(void)rts;
}
void usbd_ftdi_add_interface(uint8_t busid, struct usbd_interface *intf)
{
	intf->vendor_handler = ftdi_vendor_request_handler;
	intf->notify_handler = ftdi_notify_handler;
	usbd_add_interface(busid, intf);
}
