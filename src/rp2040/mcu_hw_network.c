#include "board.h"

#ifdef ENABLE_WIFI
#warning "WiFi support enabled"
#else
#warning "WiFi support disabled"
#endif

#ifdef ENABLE_BLUETOOTH
#include "../bluetooth.h"
#endif

#ifdef ENABLE_BLUETOOTH
#ifndef ENABLE_WIFI
#error "Bluetooth needs WiFi to be enabled!"
#endif
#warning "Bluetooth support enabled"
#else
#warning "Bluetooth support disabled"
#endif

extern CFG_TUH_MEM_SECTION struct {
  TUH_EPBUF_TYPE_DEF(tusb_desc_device_t, device);
  TUH_EPBUF_DEF(serial, 64*sizeof(uint16_t));
  TUH_EPBUF_DEF(buf, 128*sizeof(uint16_t));
} desc;

#include "../mcu_hw.h"
#include "../at_wifi.h"
#include "asix_host.h"
#include "../menu.h"
#include "../inifile.h"
#include "../sysctrl.h"
#include "hardware/clocks.h"

// the network connection state
#define NETWORK_STATUS_UNINITIALIZED        (0)
#define NETWORK_STATUS_TCPIP_INIT         (1<<0) // lwip has been initialized
#define NETWORK_STATUS_WIFI               (1<<1) // current setup is wifi based
#define NETWORK_STATUS_UP                 (1<<2) // wifi connected or ethernet up
#define NETWORK_STATUS_HAS_ADDR           (1<<3) // IP address is valid
#define NETWORK_STATUS_SNTP_STARTED       (1<<4) // sntp app is running
#define NETWORK_STATUS_TCP_CONNECTED      (1<<5) // the at wifi tcp connection is established
#define NETWORK_STATUS_WIFI_AUTO          (1<<6) // wifi started from config file (no serial at-wifi IO)
#define NETWORK_STATUS_ESP                (1<<7) // esp_wifi adapter on usb is the network interface

static uint8_t network_status = NETWORK_STATUS_UNINITIALIZED;
static bool asix_unmount_in_progress = false;

#if CFG_TUH_CDC
#warning "Adding support for serial esp32_wifi dongle"
#endif

/* ======================================================================= */
/* ======                   ASIX ethernet                        ========= */
/* ======================================================================= */

// LWIP network interface
#include "lwip/etharp.h"
#include "lwip/netif.h"
#include "lwip/dhcp.h"
#include "lwip/apps/sntp.h"
#include "lwip/tcpip.h"

static err_t netif_asix_output(struct netif *netif, struct pbuf *p) {
  if(network_status == NETWORK_STATUS_UNINITIALIZED) return ERR_OK;
  
  tuh_asix_transmit(netif, p->payload, p->tot_len);
  return ERR_OK;
}

static err_t netif_asix_low_init(struct netif *netif) {
  netif->linkoutput = netif_asix_output;
  netif->output     = etharp_output;
  netif->mtu        = 1500; 
  netif->flags      = NETIF_FLAG_BROADCAST | NETIF_FLAG_ETHARP | NETIF_FLAG_ETHERNET | NETIF_FLAG_IGMP | NETIF_FLAG_MLD6;

  return ERR_OK;
}

static void netif_link_callback(struct netif *netif) {
  usb_debugf("netif link status changed %s", netif_is_link_up(netif) ? "up" : "down");
  if(netif_is_link_up(netif)) {
    network_status |= NETWORK_STATUS_UP;

    // If status callback was missed/raced, still surface IP once link is up.
    if(!ip4_addr_isany_val(*netif_ip4_addr(netif))) {
      if(!(network_status & NETWORK_STATUS_HAS_ADDR)) {
        usb_debugf("ASIX: link up with existing ip address");
        menu_notify_ip(ip4addr_ntoa(netif_ip4_addr(netif)));
      }
      network_status |= NETWORK_STATUS_HAS_ADDR;
    }
  } else {
    network_status &= ~NETWORK_STATUS_UP;
    network_status &= ~NETWORK_STATUS_HAS_ADDR;
    if(!asix_unmount_in_progress)
      menu_notify_network_disconnected();
  }
}

#define SNTP_FALLBACK_SERVER "pool.ntp.org"

static void ntp_setup(struct netif *netif) {  
  if(!(network_status & NETWORK_STATUS_SNTP_STARTED)) {
    sntp_init();
    network_status |= NETWORK_STATUS_SNTP_STARTED;
  }
	
  // set ntp server from config if specified there
  if(inifile_config_has("ntp", "ip")) {
    for(int i=0;i<inifile_config_num_values("ntp", "ip");i++) {
      ip_addr_t sa;
      ip_addr_set_ip4_u32(&sa, htonl(inifile_config_get_ip_n("ntp", "ip", 0, i)));
      sntp_setserver(i, &sa);
    }
  }

  sntp_servermode_dhcp(!inifile_config_has("ntp", "ip"));

  // neither config.ini nor DHCP named a server: use the public pool. A server
  // from DHCP later replaces it.
  if(ip_addr_isany(sntp_getserver(0)) && sntp_getservername(0) == NULL)
    sntp_setservername(0, SNTP_FALLBACK_SERVER);
}

// this is actually called by axis _and_ the wifi
static void netif_status_callback(struct netif *netif) {
  usb_debugf("netif status changed %s", ip4addr_ntoa(netif_ip4_addr(netif)));

  // check if we got a valid IP (not ANY, which is 0.0.0.0)
  if(!ip4_addr_isany_val(*netif_ip4_addr(netif))) {
    if(!(network_status & NETWORK_STATUS_HAS_ADDR)) {
      // just got an ip address, start services
      usb_debugf("just got an ip address");
      menu_notify_ip(ip4addr_ntoa(netif_ip4_addr(netif)));

      // display what sntp server is actually set (via DHCP)
      usb_debugf("SNTP server 0 is %s", ip4addr_ntoa(sntp_getserver(0)));
      ntp_setup(NULL);  // re-setup as dhcp may have been overwritten the ntp address
    }
    
    network_status |=  NETWORK_STATUS_HAS_ADDR;
  } else {
    network_status &= ~NETWORK_STATUS_HAS_ADDR;
    if(!asix_unmount_in_progress)
      menu_notify_network_disconnected();
  }
}
  
// re-use parts of the existing PICO/WIFI integration
#include "pico/async_context_freertos.h"
#include "pico/lwip_freertos.h"
#include "pico/cyw43_arch.h"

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

// set the name server of a static network config if config.ini names one
#include "lwip/dns.h"
static void netif_set_static_dns(void) {
  if(!inifile_config_has("network", "dns")) return;
  ip_addr_t dns;
  ip_addr_set_ip4_u32(&dns, htonl(inifile_config_get_ip("network", "dns", 0)));
  dns_setserver(0, &dns);
}

static void netif_up(struct netif *netif) {
  usb_debugf("netif_up(%c%c)", netif->name[0], netif->name[1]);
  
  // assign callbacks for link and status
  netif_set_link_callback(netif, netif_link_callback);
  netif_set_status_callback(netif, netif_status_callback);  

  // set the default interface and bring it up
  netif_set_default(netif);
  netif_set_up(netif);

  ntp_setup(netif);
    
  // Start DHCP client unless configured not to do so
  if(inifile_config_get_int("network", "mode", 1) == 1)    
    dhcp_start(netif);
  else {
    // set static network config. Default is 192.168.0.2/24 and gateway 192.168.0.1
    ip_addr_t ipaddr, netmask, gw;
    ip_addr_set_ip4_u32(&ipaddr, htonl(inifile_config_get_ip("network", "ip", 0xc0a80002)));
    ip_addr_set_ip4_u32(&netmask, htonl(inifile_config_get_ip("network", "mask", 0xffffff00)));
    ip_addr_set_ip4_u32(&gw, htonl(inifile_config_get_ip("network", "gw", 0xc0a80001)));
    netif_set_addr(netif, &ipaddr, &netmask, &gw);
    netif_set_static_dns();
  }
}

static void asix_net_register(asixh_interface_t *itf) {
  if(!(network_status & NETWORK_STATUS_TCPIP_INIT)) {
    usb_debugf("Ignoring USB network device since TCP stack is not initialized");
    return;
  }

  // if wifi has been connected, then no USB networking device will be accepted
  if((network_status & NETWORK_STATUS_UP) &&
     (network_status & NETWORK_STATUS_WIFI)) {
    usb_debugf("Ignoring USB network device since WIFI is connected");
    return;
  }

  // It is actually possible to register the usb network if wifi is
  // available but not connected. However, from this point on in this session, wifi is not
  // being used anymore, even if the usb network device is being unplugged.  
  network_status &= ~NETWORK_STATUS_WIFI;
  
  memcpy(itf->netif.hwaddr, itf->mac, ETH_HWADDR_LEN);
  itf->netif.hwaddr_len = ETH_HWADDR_LEN;
    
  // initialize the ASIX Ethernet network interface
  netif_add(&itf->netif, IP4_ADDR_ANY, IP4_ADDR_ANY, IP4_ADDR_ANY, NULL,
	    netif_asix_low_init, netif_input);
  
  itf->netif.name[0] = 'e';
  itf->netif.name[1] = '0';

  netif_up(&itf->netif);
}

void tuh_asix_mount_cb(asixh_interface_t *itf) {
  usb_debugf("%s(%d)", __FUNCTION__, itf->dev_addr);
  
  uint8_t xfer_result = tuh_descriptor_get_device_sync(itf->dev_addr, &desc.device, 18);
  if (XFER_RESULT_SUCCESS != xfer_result) {
    usb_debugf("Failed to get device descriptor");
    return;
  }
  
  usb_debugf("ID[%04x:%04x] ASIX Device", desc.device.idVendor, desc.device.idProduct);
  usb_debugf("Device Descriptor:");
  usb_debugf("  bLength             %u", desc.device.bLength);
  usb_debugf("  bDescriptorType     %u", desc.device.bDescriptorType);
  usb_debugf("  bcdUSB              %04x", desc.device.bcdUSB);
  usb_debugf("  bDeviceClass        %u", desc.device.bDeviceClass);
  usb_debugf("  bDeviceSubClass     %u", desc.device.bDeviceSubClass);
  usb_debugf("  bDeviceProtocol     %u", desc.device.bDeviceProtocol);
  usb_debugf("  bMaxPacketSize0     %u", desc.device.bMaxPacketSize0);
  usb_debugf("  idVendor            0x%04x", desc.device.idVendor);
  usb_debugf("  idProduct           0x%04x", desc.device.idProduct);
  usb_debugf("  bcdDevice           %04x", desc.device.bcdDevice);

  asix_net_register(itf);
}

// Invoked when device with asix device is un-mounted
void tuh_asix_umount_cb(asixh_interface_t *itf) {
  usb_debugf("[%u] ASIX Device is unmounted", itf->dev_addr);

  // ignore unmount if tcpip stack isn't even initialzed or
  // if wifi setup is active
  if(!(network_status & NETWORK_STATUS_TCPIP_INIT) ||
     (network_status & NETWORK_STATUS_WIFI)) {

    if(network_status & NETWORK_STATUS_WIFI)
      usb_debugf("Ignoring USB network device since WIFI interface has been detected");
    
    if(!(network_status & NETWORK_STATUS_TCPIP_INIT))
      usb_debugf("Ignoring USB network device since TCP stack is not initialized");

    return;
  }
  
  asix_unmount_in_progress = true;

  netif_set_down(&itf->netif);

  // unregister netif from stack
  netif_remove(&itf->netif);

  asix_unmount_in_progress = false;

  // On USB unplug, always show a network-down OSD message.
  menu_notify(MENU_EVENT_NETWORK_DISCONNECTED);
}

static void asix_net_task(__attribute__((unused)) void *parms) {
  // setup async context exactly like the cyw43 does it
  async_context_t *context = cyw43_arch_async_context();
  if (!context) {
    context = cyw43_arch_init_default_async_context();
    cyw43_arch_set_async_context(context);
  }

  lwip_freertos_init(context);
  network_status |= NETWORK_STATUS_TCPIP_INIT;

  vTaskDelete(NULL);
}  

void mcu_hw_asix_start(void) {      
  // start a init thread
  xTaskCreate(asix_net_task, (char *)"asix_net_task", 2048, NULL, configMAX_PRIORITIES-10, NULL);
}
  
/* ======================================================================= */
/* ======          esp_wifi serial-to-WiFi bridge on USB          ========= */
/* ======================================================================= */

// An ESP32 running the esp_wifi firmware (esp_wifi), attached via
// its USB-serial converter (CP210x, CH34x, FTDI or CDC-ACM). The ESP32 passes
// raw Ethernet frames between the serial link and its WiFi station interface,
// so it is used much like the ASIX adapter: lwip runs here and owns the IP
// address, DHCP, ARP etc. A small command channel on the same link handles
// scanning and connecting. See esp_wifi/README.md for the wire protocol.
//
// Who does what:
// - USB task: decodes the received SLIP frames (tuh_cdc_rx_cb()) and moves
//   the queued TX data into the CDC FIFO (mcu_hw_esp_wifi_poll()). Only this
//   task calls tinyusb.
// - esp_wifi task: handles mount, unmount and the events of the ESP32 and
//   (un)registers the netif.
// - any other task: sends commands (scan, connect) and waits for the answer.

#if CFG_TUH_CDC
#include "lwip/tcpip.h"
#include "stream_buffer.h"
#include "semphr.h"
#include "queue.h"

// ---- wire protocol, keep in sync with esp_wifi/main/proto.h ----
#define ESP_PROTO_VERSION      1

#define ESP_SLIP_END           0xC0
#define ESP_SLIP_ESC           0xDB
#define ESP_SLIP_ESC_END       0xDC
#define ESP_SLIP_ESC_ESC       0xDD

#define ESP_ETH_MIN            14
#define ESP_ETH_MAX            1514
#define ESP_PAYLOAD_MAX        ESP_ETH_MAX
#define ESP_FRAME_MAX          (1 + ESP_PAYLOAD_MAX + 2)   // type, payload, crc

#define ESP_FT_ETH             0x00  // both directions: raw Ethernet II frame
#define ESP_FT_CMD             0x01  // host -> ESP: cmd(1) tag(1) args
#define ESP_FT_RSP             0x02  // ESP -> host: cmd(1) tag(1) status(1) data
#define ESP_FT_EVT             0x03  // ESP -> host: evt(1) data

#define ESP_CMD_GET_INFO       0x01
#define ESP_CMD_GET_STATUS     0x02
#define ESP_CMD_SCAN           0x03
#define ESP_CMD_CONNECT        0x04
#define ESP_CMD_DISCONNECT     0x05
#define ESP_CMD_SET_BAUD       0x08   // esp_wifi 0.2+

#define ESP_ST_OK              0x00
#define ESP_ST_ERR_INVALID     0x01
#define ESP_ST_ERR_BUSY        0x02
#define ESP_ST_GONE            0xff  // local: the adapter was unplugged

#define ESP_EVT_BOOT           0x01  // proto_version(1) mac(6)
#define ESP_EVT_LINK_UP        0x02  // bssid(6) channel(1) ssid_len(1) ssid
#define ESP_EVT_LINK_DOWN      0x03  // reason(1)

#define ESP_STATE_CONNECTED    2

// the rate both sides start with, see CFG_TUH_CDC_LINE_CODING_ON_ENUM
#define ESP_BAUD_DEFAULT       921600
#define ESP_BAUD_CONFIRM_MS    3000   // the ESP32 falls back if not confirmed

// ---- local setup ----
#define ESP_CMD_ARGS_MAX       (1 + 1 + 32 + 1 + 64)   // CONNECT: flags, ssid, pass
#define ESP_TX_STREAM_SIZE     4096   // SLIP encoded frames waiting for the USB task
#define ESP_EVT_QUEUE_LEN      8

// requests to the esp_wifi task, besides the ESP_EVT_* events of the ESP32
#define ESP_EV_MOUNT           0x81
#define ESP_EV_UMOUNT          0x82
#define ESP_EV_SCAN            0x83   // mcu_hw_wifi_scan_start()

typedef struct {
  uint8_t type;
  uint8_t reason;     // ESP_EVT_LINK_DOWN
  uint8_t mac[6];     // ESP_EVT_BOOT
} esp_event_t;

// RAM is tight, so the large buffers are allocated from the FreeRTOS heap
// once the first adapter is plugged in
static struct {
  volatile int8_t idx;           // cdc interface index, -1 if none
  volatile bool registered;      // netif is registered with lwip
  bool autoconnect;              // connect as set in config.ini once it's read
  bool attach_reset;             // a reset has been tried to wake the ESP32 up
  volatile uint8_t reset_state;  // ESP32 reset via DTR/RTS, run by the USB task
  TickType_t reset_tick;
  volatile uint32_t link_ups;    // number of LINK_UP events
  uint32_t baud;                 // current rate of the link
  uint32_t target_baud;          // [esp] esp_baud, 0 = keep the default
  volatile uint32_t baud_req;    // rate change of this side, run by the USB task
  volatile bool baud_done;
  volatile TickType_t last_rx;   // last valid frame from the ESP32
  struct netif netif;
  uint8_t mac[6];

  // SLIP decoder, USB task only
  uint8_t *rx_buf;
  uint16_t rx_len;
  bool rx_esc, rx_bad;

  // TX: any task SLIP encodes complete frames into tx_stream, the USB task
  // moves them into the CDC FIFO
  StreamBufferHandle_t tx_stream;
  SemaphoreHandle_t tx_mutex;

  // commands, one at a time
  SemaphoreHandle_t cmd_mutex;
  SemaphoreHandle_t rsp_sem;
  uint8_t tag;
  volatile int16_t rsp_tag;      // tag of the awaited response, -1 if none
  uint8_t rsp_status;
  uint8_t *rsp_buf;
  uint16_t rsp_max, rsp_len;

  QueueHandle_t evt_queue;
  mcu_hw_wifi_scan_cb_func scan_cb;
} esp = { .idx = -1, .rsp_tag = -1 };

static inline bool esp_active(void) {
  return network_status & NETWORK_STATUS_ESP;
}

// CRC-16/CCITT-FALSE, the crc of each frame
static uint16_t esp_crc16(uint16_t crc, uint8_t b) {
  crc ^= b << 8;
  for(int i=0;i<8;i++)
    crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1;
  return crc;
}

/* ---------------------------- SLIP transmit ---------------------------- */

typedef struct {
  bool write;         // false: only count the encoded size
  uint32_t len;       // the encoded size when counting
  uint16_t crc;
  uint8_t fill;
  uint8_t buf[64];
} esp_slip_tx_t;

static void esp_tx_raw(esp_slip_tx_t *s, uint8_t b) {
  if(!s->write) { s->len++; return; }

  s->buf[s->fill++] = b;
  if(s->fill == sizeof(s->buf)) {
    xStreamBufferSend(esp.tx_stream, s->buf, s->fill, 0);
    s->fill = 0;
  }
}

static void esp_tx_data(esp_slip_tx_t *s, const uint8_t *data, uint16_t len, bool crc) {
  while(len--) {
    uint8_t b = *data++;
    if(crc && s->write) s->crc = esp_crc16(s->crc, b);

    if(b == ESP_SLIP_END)      { esp_tx_raw(s, ESP_SLIP_ESC); b = ESP_SLIP_ESC_END; }
    else if(b == ESP_SLIP_ESC) { esp_tx_raw(s, ESP_SLIP_ESC); b = ESP_SLIP_ESC_ESC; }
    esp_tx_raw(s, b);
  }
}

// a frame is: END type hdr pbuf-data crc16(big endian) END
static void esp_tx_frame(esp_slip_tx_t *s, uint8_t type, const uint8_t *hdr, uint16_t hlen, struct pbuf *p) {
  s->crc = 0xffff;
  esp_tx_raw(s, ESP_SLIP_END);     // the leading END flushes line noise
  esp_tx_data(s, &type, 1, true);
  if(hlen) esp_tx_data(s, hdr, hlen, true);
  for(struct pbuf *q = p; q; q = q->next) {
    esp_tx_data(s, q->payload, q->len, true);
    if(q->len == q->tot_len) break;  // last pbuf of this packet
  }

  if(s->write) {
    uint8_t crc[2] = { s->crc >> 8, s->crc & 0xff };
    esp_tx_data(s, crc, 2, false);
  } else
    s->len += 4;                     // the crc, both bytes may need escaping

  esp_tx_raw(s, ESP_SLIP_END);
  if(s->write && s->fill)
    xStreamBufferSend(esp.tx_stream, s->buf, s->fill, 0);
}

// Queues a frame for the USB task. Only complete frames are queued: if there
// is no room within the wait time the frame is dropped.
static bool esp_send(uint8_t type, const uint8_t *hdr, uint16_t hlen, struct pbuf *p, TickType_t wait) {
  if(esp.idx < 0 || !esp.tx_stream) return false;

  TickType_t start = xTaskGetTickCount();
  if(xSemaphoreTake(esp.tx_mutex, wait) != pdTRUE) return false;

  esp_slip_tx_t s = { .write = false };
  esp_tx_frame(&s, type, hdr, hlen, p);

  // tx_mutex keeps other writers out, and the USB task only makes room
  while(xStreamBufferSpacesAvailable(esp.tx_stream) < s.len) {
    if(esp.idx < 0 || xTaskGetTickCount() - start >= wait) {
      xSemaphoreGive(esp.tx_mutex);
      return false;
    }
    vTaskDelay(1);
  }

  s.write = true;
  esp_tx_frame(&s, type, hdr, hlen, p);
  xSemaphoreGive(esp.tx_mutex);
  return true;
}

// lwip netif output, called with the tcpip core lock held
static err_t esp_netif_output(struct netif *netif, struct pbuf *p) {
  if(p->tot_len < ESP_ETH_MIN || p->tot_len > ESP_ETH_MAX)
    return ERR_IF;

  // the ESP32 drops everything while it's not connected anyway
  if(!netif_is_link_up(netif))
    return ERR_OK;

  // never block lwip: drop the frame if the link is congested, like any
  // NIC does. TCP will resend it
  esp_send(ESP_FT_ETH, NULL, 0, p, 0);
  return ERR_OK;
}

static err_t esp_netif_init(struct netif *netif) {
  netif->linkoutput = esp_netif_output;
  netif->output     = etharp_output;
  netif->mtu        = 1500;
  netif->flags      = NETIF_FLAG_BROADCAST | NETIF_FLAG_ETHARP | NETIF_FLAG_ETHERNET | NETIF_FLAG_IGMP | NETIF_FLAG_MLD6;

  // an 802.11 station can only send under its own MAC, so the netif uses
  // the one of the ESP32
  memcpy(netif->hwaddr, esp.mac, ETH_HWADDR_LEN);
  netif->hwaddr_len = ETH_HWADDR_LEN;

  return ERR_OK;
}

/* ----------------------------- USB task -------------------------------- */

static void esp_rx_frame(const uint8_t *f, uint16_t len) {
  uint16_t crc = 0xffff;
  for(int i=0;i<len-2;i++) crc = esp_crc16(crc, f[i]);
  if(crc != ((f[len-2] << 8) | f[len-1]))
    return;     // corrupted, or e.g. the ESP32 boot ROM text
  esp.last_rx = xTaskGetTickCount();

  const uint8_t *p = f + 1;
  uint16_t plen = len - 3;

  switch(f[0]) {
  case ESP_FT_ETH:
    if(plen >= ESP_ETH_MIN && esp.registered) {
      struct pbuf *pb = pbuf_alloc(PBUF_RAW, plen, PBUF_POOL);
      if(pb) {
        pbuf_take(pb, p, plen);
        // netif.input is tcpip_input(), which is safe from any task
        if(esp.netif.input(pb, &esp.netif) != ERR_OK)
          pbuf_free(pb);
      }
    }
    break;

  case ESP_FT_RSP:
    if(plen >= 3) {
      bool done = false;
      taskENTER_CRITICAL();
      if(esp.rsp_tag == p[1]) {
        esp.rsp_status = p[2];
        esp.rsp_len = (plen - 3 < esp.rsp_max) ? plen - 3 : esp.rsp_max;
        if(esp.rsp_len) memcpy(esp.rsp_buf, p + 3, esp.rsp_len);
        esp.rsp_tag = -1;
        done = true;
      }
      taskEXIT_CRITICAL();
      if(done) xSemaphoreGive(esp.rsp_sem);
    }
    break;

  case ESP_FT_EVT:
    if(plen >= 1) {
      esp_event_t ev = { .type = p[0] };
      if(ev.type == ESP_EVT_BOOT && plen >= 8)       memcpy(ev.mac, p + 2, 6);
      if(ev.type == ESP_EVT_LINK_DOWN && plen >= 2)  ev.reason = p[1];
      xQueueSend(esp.evt_queue, &ev, 0);
    }
    break;
  }
}

static void esp_rx_byte(uint8_t b) {
  if(b == ESP_SLIP_END) {
    if(!esp.rx_bad && esp.rx_len >= 3)
      esp_rx_frame(esp.rx_buf, esp.rx_len);
    esp.rx_len = 0;
    esp.rx_esc = esp.rx_bad = false;
    return;
  }
  if(esp.rx_bad) return;    // skip to the next END

  if(esp.rx_esc) {
    esp.rx_esc = false;
    if(b == ESP_SLIP_ESC_END)      b = ESP_SLIP_END;
    else if(b == ESP_SLIP_ESC_ESC) b = ESP_SLIP_ESC;
    else { esp.rx_bad = true; return; }
  } else if(b == ESP_SLIP_ESC) {
    esp.rx_esc = true;
    return;
  }

  if(esp.rx_len >= ESP_FRAME_MAX) { esp.rx_bad = true; return; }
  esp.rx_buf[esp.rx_len++] = b;
}

// Invoked when received new data
void tuh_cdc_rx_cb(uint8_t idx) {
  uint8_t buf[64];
  uint32_t n;

  while((n = tuh_cdc_read(idx, buf, sizeof(buf))) > 0)
    if(idx == esp.idx)
      for(uint32_t i=0;i<n;i++)
        esp_rx_byte(buf[i]);
}

static void esp_line_state_cb(__attribute__((unused)) tuh_xfer_t *xfer) { }

static void esp_baud_cb(tuh_xfer_t *xfer) {
  esp.baud_done = (xfer->result == XFER_RESULT_SUCCESS);
}

// Resets the ESP32 via the usual auto reset circuit of the ESP32 boards:
// RTS asserted alone pulls EN low, both asserted keep EN and GPIO0 high.
static void esp_reset_poll(uint8_t idx) {
  switch(esp.reset_state) {
  case 1:   // EN low
    if(tuh_cdc_set_control_line_state(idx, CDC_CONTROL_LINE_STATE_RTS, esp_line_state_cb, 0)) {
      esp.reset_tick = xTaskGetTickCount();
      esp.reset_state = 2;
    }
    break;

  case 2:   // EN high again after 100ms, GPIO0 high: normal boot
    if(xTaskGetTickCount() - esp.reset_tick >= pdMS_TO_TICKS(100) &&
       tuh_cdc_set_control_line_state(idx, CDC_CONTROL_LINE_STATE_DTR | CDC_CONTROL_LINE_STATE_RTS,
                                      esp_line_state_cb, 0))
      esp.reset_state = 0;
    break;
  }
}

// called frequently from the USB task
void mcu_hw_esp_wifi_poll(void) {
  int8_t idx = esp.idx;
  if(idx < 0) return;

  if(esp.reset_state) esp_reset_poll(idx);

  uint32_t baud = esp.baud_req;
  if(baud && tuh_cdc_set_baudrate(idx, baud, esp_baud_cb, 0))
    esp.baud_req = 0;

  if(xStreamBufferIsEmpty(esp.tx_stream)) return;

  uint32_t avail = tuh_cdc_write_available(idx);
  bool written = false;
  while(avail) {
    uint8_t buf[64];
    size_t n = xStreamBufferReceive(esp.tx_stream, buf, avail < sizeof(buf) ? avail : sizeof(buf), 0);
    if(!n) break;
    tuh_cdc_write(idx, buf, n);
    avail -= n;
    written = true;
  }
  // tinyusb sends the rest of the FIFO once this transfer is done
  if(written) tuh_cdc_write_flush(idx);
}

/* ----------------------------- commands -------------------------------- */

// Sends a command and waits for the response. Returns the status of the
// response or -1 if there was none. Up to rsp_max bytes of the response data
// are copied to rsp and their number to *rsp_len. Never call this from the
// USB task, which delivers the response.
static int esp_command(uint8_t cmd, const uint8_t *args, uint16_t alen,
                       uint8_t *rsp, uint16_t rsp_max, uint16_t *rsp_len, uint32_t timeout_ms) {
  if(rsp_len) *rsp_len = 0;
  if(esp.idx < 0 || !esp.cmd_mutex || alen > ESP_CMD_ARGS_MAX) return -1;

  // a scan holds this for some seconds
  if(xSemaphoreTake(esp.cmd_mutex, pdMS_TO_TICKS(20000)) != pdTRUE) return -1;

  uint8_t hdr[2 + ESP_CMD_ARGS_MAX];
  hdr[0] = cmd;
  hdr[1] = ++esp.tag;
  if(alen) memcpy(hdr + 2, args, alen);

  xSemaphoreTake(esp.rsp_sem, 0);    // a late answer to an earlier command
  taskENTER_CRITICAL();
  esp.rsp_buf = rsp;
  esp.rsp_max = rsp ? rsp_max : 0;
  esp.rsp_len = 0;
  esp.rsp_tag = hdr[1];
  taskEXIT_CRITICAL();

  int ret = -1;
  if(esp_send(ESP_FT_CMD, hdr, alen + 2, NULL, pdMS_TO_TICKS(1000)) &&
     xSemaphoreTake(esp.rsp_sem, pdMS_TO_TICKS(timeout_ms)) == pdTRUE)
    ret = esp.rsp_status;

  taskENTER_CRITICAL();
  esp.rsp_tag = -1;                  // ignore an answer after the timeout
  taskEXIT_CRITICAL();

  if(rsp_len && ret >= 0) *rsp_len = esp.rsp_len;
  xSemaphoreGive(esp.cmd_mutex);
  return ret;
}

// returns the link state of the ESP32 or -1, ssid (33 bytes) if connected
static int esp_get_status(char *ssid) {
  uint8_t s[48];
  uint16_t len;
  ssid[0] = '\0';

  if(esp_command(ESP_CMD_GET_STATUS, NULL, 0, s, sizeof(s), &len, 2000) != ESP_ST_OK || len < 1)
    return -1;

  // state(1) bssid(6) channel(1) rssi(1) authmode(1) ssid_len(1) ssid last_reason(1)
  if(s[0] == ESP_STATE_CONNECTED && len >= 11 && s[10] <= 32 && len >= 11 + s[10]) {
    memcpy(ssid, s + 11, s[10]);
    ssid[s[10]] = '\0';
  }
  return s[0];
}

static int esp_connect_start(const char *ssid, const char *key) {
  size_t slen = strlen(ssid), klen = strlen(key);
  if(!slen || slen > 32 || klen > 64) return ESP_ST_ERR_INVALID;

  uint8_t args[ESP_CMD_ARGS_MAX];
  args[0] = 0;   // don't store in the ESP32's flash, config.ini is the setup
  args[1] = slen;
  memcpy(args + 2, ssid, slen);
  args[2 + slen] = klen;
  memcpy(args + 3 + slen, key, klen);

  return esp_command(ESP_CMD_CONNECT, args, 3 + slen + klen, NULL, 0, NULL, 2000);
}

static void esp_disconnect(void) {
  uint8_t flags = 0;   // keep credentials stored in the ESP32, if any
  esp_command(ESP_CMD_DISCONNECT, &flags, 1, NULL, 0, NULL, 2000);
}

static const char *esp_auth_str(uint8_t mode) {
  // esp-idf wifi_auth_mode_t
  static const char *names[] = {
    "OPEN", "WEP", "WPA PSK", "WPA2 PSK", "WPA WPA2 PSK", "ENTERPRISE",
    "WPA3 PSK", "WPA2 WPA3 PSK", "WAPI", "OWE" };
  return (mode < sizeof(names)/sizeof(names[0])) ? names[mode] : "<unknown>";
}

// Scans for networks. The results are passed to cb or, without cb, printed
// to the AT interface
static bool esp_scan(mcu_hw_wifi_scan_cb_func cb) {
  uint8_t *buf = pvPortMalloc(ESP_PAYLOAD_MAX);
  if(!buf) return false;

  uint16_t len;
  if(esp_command(ESP_CMD_SCAN, NULL, 0, buf, ESP_PAYLOAD_MAX, &len, 15000) != ESP_ST_OK || len < 1) {
    vPortFree(buf);
    return false;
  }

  // count(1), count * { bssid(6) channel(1) rssi(1) authmode(1) ssid_len(1) ssid }
  uint16_t n = 1;
  for(int i=0; i<buf[0] && n + 10 <= len; i++) {
    uint8_t slen = buf[n+9];
    if(slen > 32 || n + 10 + slen > len) break;

    const char *ssid = (const char*)buf + n + 10;
    int rssi = (int8_t)buf[n+7];
    debugf("ssid: %.*s rssi: %d chan: %d sec: %u", slen, ssid, rssi, buf[n+6], buf[n+8]);

    if(cb) {
      // it's up to the callee to free this
      mcu_hw_scan_result_t *res = pvPortMalloc(sizeof(mcu_hw_scan_result_t));
      char *s = pvPortMalloc(slen + 1);
      if(res && s) {
        memcpy(s, ssid, slen);
        s[slen] = '\0';
        res->ssid = s;
        res->next = NULL;
        cb(res);
      } else {
        vPortFree(res);
        vPortFree(s);
      }
    } else {
      char str[74];
      snprintf(str, sizeof(str), "SSID %.*s, RSSI %d, CH %d, %s\r\n",
               slen, ssid, rssi, buf[n+6], esp_auth_str(buf[n+8]));
      at_wifi_puts(str);
    }
    n += 10 + slen;
  }

  vPortFree(buf);
  return true;
}

/* --------------------------- esp_wifi task ----------------------------- */

// changes the rate of this side, the USB task does it
static bool esp_host_baud(uint32_t baud) {
  esp.baud_done = false;
  esp.baud_req = baud;
  for(int i=0;i<50 && !esp.baud_done && esp.idx >= 0;i++)
    vTaskDelay(pdMS_TO_TICKS(10));
  return esp.baud_done;
}

// PIO-USB moves one packet per endpoint and 1ms USB frame. At 921600 baud
// the ESP32 may send faster than that and there is no flow control, so the
// USB-serial chip overflows and loses larger frames, e.g. of uploads.
// [esp] esp_baud in config.ini (e.g. 460800) lowers the rate of the link.
static void esp_set_link_baud(void) {
  uint32_t baud = esp.target_baud;
  if(!baud || baud == esp.baud) return;

  uint8_t a[4] = { baud, baud >> 8, baud >> 16, baud >> 24 };
  int st = esp_command(ESP_CMD_SET_BAUD, a, sizeof(a), NULL, 0, NULL, 1000);
  if(st != ESP_ST_OK) {
    debugf("ESP: can't set baud %" PRIu32 " (%d), esp_wifi 0.2+ needed", baud, st);
    return;
  }

  // any valid frame at the new rate confirms it to the ESP32
  if(esp_host_baud(baud))
    for(int i=0;i<3;i++)
      if(esp_command(ESP_CMD_GET_INFO, NULL, 0, NULL, 0, NULL, 500) == ESP_ST_OK) {
        esp.baud = baud;
        debugf("ESP: baud %" PRIu32, baud);
        return;
      }

  debugf("ESP: no answer at baud %" PRIu32 ", staying at %" PRIu32, baud, esp.baud);
  esp_host_baud(esp.baud);
  vTaskDelay(pdMS_TO_TICKS(ESP_BAUD_CONFIRM_MS + 500));   // until the ESP32 is back
}

static void esp_set_link(bool up) {
  if(!esp.registered) return;

  // netif_link_callback() follows and updates network_status
  LOCK_TCPIP_CORE();
  if(up) netif_set_link_up(&esp.netif);
  else   netif_set_link_down(&esp.netif);
  UNLOCK_TCPIP_CORE();
}

static void esp_detach(void) {
  esp.autoconnect = false;
  if(!esp.registered) return;

  debugf("ESP: removing network interface");
  esp.registered = false;

  LOCK_TCPIP_CORE();
  asix_unmount_in_progress = true;   // a single notification follows below
  netif_set_down(&esp.netif);
  dhcp_cleanup(&esp.netif);
  netif_remove(&esp.netif);
  asix_unmount_in_progress = false;
  UNLOCK_TCPIP_CORE();

  network_status &= ~(NETWORK_STATUS_ESP | NETWORK_STATUS_UP | NETWORK_STATUS_HAS_ADDR);
  menu_notify(MENU_EVENT_NETWORK_DISCONNECTED);
}

static void esp_attach(void) {
  if(esp.idx < 0 || esp.registered) return;

  // the adapter may be found before lwip is running
  for(int i=0;i<50 && !(network_status & NETWORK_STATUS_TCPIP_INIT);i++)
    vTaskDelay(pdMS_TO_TICKS(100));

  if(!(network_status & NETWORK_STATUS_TCPIP_INIT)) {
    debugf("ESP: ignored since TCP stack is not initialized");
    return;
  }

  // like the ASIX: not used if the onboard wifi is already connected
  if((network_status & NETWORK_STATUS_UP) && (network_status & NETWORK_STATUS_WIFI)) {
    debugf("ESP: ignored since WIFI is connected");
    return;
  }

  // GET_INFO: proto_version(1) mac(6) max_eth(2) fw_version(string)
  uint8_t info[48];
  uint16_t len = 0;
  int st = -1;
  for(int i=0;i<3 && st != ESP_ST_OK && esp.idx >= 0;i++)
    st = esp_command(ESP_CMD_GET_INFO, NULL, 0, info, sizeof(info)-1, &len, 1000);

  if(st != ESP_ST_OK || len < 9) {
    if(esp.idx >= 0 && !esp.attach_reset) {
      // e.g. it's still in the boot loader. Its BOOT event retries
      debugf("ESP: no answer, resetting it");
      esp.attach_reset = true;
      esp.reset_state = 1;
    } else
      debugf("ESP: no answer, does it run the esp_wifi firmware?");
    return;
  }

  info[len] = '\0';
  if(info[0] != ESP_PROTO_VERSION) {
    debugf("ESP: unsupported protocol version %d", info[0]);
    return;
  }

  memcpy(esp.mac, info+1, 6);
  debugf("ESP: firmware '%s', MAC %02x:%02x:%02x:%02x:%02x:%02x", (char*)info+9,
         esp.mac[0], esp.mac[1], esp.mac[2], esp.mac[3], esp.mac[4], esp.mac[5]);

  // like the ASIX: the onboard wifi isn't used for the rest of this session
  network_status &= ~NETWORK_STATUS_WIFI;

  LOCK_TCPIP_CORE();
  netif_add(&esp.netif, IP4_ADDR_ANY4, IP4_ADDR_ANY4, IP4_ADDR_ANY4, NULL,
            esp_netif_init, tcpip_input);
  esp.netif.name[0] = 'w';
  esp.netif.name[1] = 'e';
  netif_up(&esp.netif);
  UNLOCK_TCPIP_CORE();

  esp.registered = true;
  network_status |= NETWORK_STATUS_ESP;

  // the ESP32 keeps its connection while this side reboots
  char ssid[33];
  if(esp_get_status(ssid) == ESP_STATE_CONNECTED) {
    debugf("ESP: is connected to '%s'", ssid);
    esp_set_link(true);
  }

  esp.autoconnect = true;
}

// connect as set in config.ini, the ESP32 retries in the background
static void esp_autoconnect(void) {
  esp.target_baud = inifile_config_get_int("esp", "esp_baud", 0);
  esp_set_link_baud();

  if(!inifile_config_has("wifi", "ssid") || !inifile_config_has("wifi", "pass")) {
    debugf("ESP: No WiFi setup");
    return;
  }

  char *ssid = inifile_config_get_str("wifi", "ssid");

  // CONNECT drops the link first, so don't reconnect needlessly
  char cur[33];
  if(esp_get_status(cur) == ESP_STATE_CONNECTED && !strcmp(cur, ssid)) {
    debugf("ESP: already connected to '%s'", ssid);
    return;
  }

  debugf("ESP: connecting to WiFi '%s'", ssid);
  if(esp_connect_start(ssid, inifile_config_get_str("wifi", "pass")) != ESP_ST_OK)
    debugf("ESP: connect failed");
}

static void esp_wifi_task(__attribute__((unused)) void *parms) {
  esp_event_t ev;

  for(;;) {
    if(xQueueReceive(esp.evt_queue, &ev, pdMS_TO_TICKS(500)) == pdTRUE) {
      switch(ev.type) {
      case ESP_EV_MOUNT:
        esp_detach();          // the old one, if unplugged and replugged quickly
        esp.attach_reset = false;
        esp_attach();
        break;

      case ESP_EV_UMOUNT:
        esp_detach();
        break;

      case ESP_EV_SCAN:
        if(!esp_scan(esp.scan_cb))
          debugf("ESP: scan failed");
        break;

      case ESP_EVT_BOOT:
        debugf("ESP: booted");
        if(!esp.registered)
          esp_attach();
        else {
          // it has been reset and is not connected anymore
          esp_set_link(false);
          esp.autoconnect = true;
        }
        break;

      case ESP_EVT_LINK_UP:
        debugf("ESP: link up");
        esp_set_link(true);
        esp.link_ups++;
        break;

      case ESP_EVT_LINK_DOWN:
        debugf("ESP: link down, reason %d", ev.reason);
        esp_set_link(false);
        break;
      }
    }

    // an UMOUNT event may have been lost if the queue was full
    if(esp.idx < 0 && esp.registered)
      esp_detach();

    // A reset puts the ESP32 back to its default rate, and its BOOT event
    // can't be read at the lowered one. So check a quiet link now and then
    if(esp.registered && esp.baud != ESP_BAUD_DEFAULT &&
       xTaskGetTickCount() - esp.last_rx > pdMS_TO_TICKS(5000) &&
       esp_command(ESP_CMD_GET_STATUS, NULL, 0, NULL, 0, NULL, 1000) < 0 &&
       esp_command(ESP_CMD_GET_STATUS, NULL, 0, NULL, 0, NULL, 1000) < 0 &&
       esp.idx >= 0) {
      debugf("ESP: no answer at baud %" PRIu32 ", reattaching", esp.baud);
      esp_detach();
      esp_host_baud(ESP_BAUD_DEFAULT);
      esp.baud = ESP_BAUD_DEFAULT;
      esp.attach_reset = false;
      esp_attach();
    }

    // all pending events have been handled (e.g. a BOOT right after the
    // MOUNT) and config.ini has been read: connect as configured there
    if(esp.registered && esp.autoconnect && inifile_config_is_read() &&
       !uxQueueMessagesWaiting(esp.evt_queue)) {
      esp.autoconnect = false;
      esp_autoconnect();
    }
  }
}

// runs in the USB task on the first mount
static bool esp_init(void) {
  if(esp.evt_queue) return true;

  esp.rx_buf    = pvPortMalloc(ESP_FRAME_MAX);
  esp.tx_stream = xStreamBufferCreate(ESP_TX_STREAM_SIZE, 1);
  esp.tx_mutex  = xSemaphoreCreateMutex();
  esp.cmd_mutex = xSemaphoreCreateMutex();
  esp.rsp_sem   = xSemaphoreCreateBinary();
  esp.evt_queue = xQueueCreate(ESP_EVT_QUEUE_LEN, sizeof(esp_event_t));

  if(esp.rx_buf && esp.tx_stream && esp.tx_mutex && esp.cmd_mutex && esp.rsp_sem && esp.evt_queue &&
     xTaskCreate(esp_wifi_task, "esp_wifi", 1024, NULL, configMAX_PRIORITIES-10, NULL) == pdPASS)
    return true;

  usb_debugf("ESP: out of memory");
  vPortFree(esp.rx_buf);
  if(esp.tx_stream) vStreamBufferDelete(esp.tx_stream);
  if(esp.tx_mutex)  vSemaphoreDelete(esp.tx_mutex);
  if(esp.cmd_mutex) vSemaphoreDelete(esp.cmd_mutex);
  if(esp.rsp_sem)   vSemaphoreDelete(esp.rsp_sem);
  if(esp.evt_queue) vQueueDelete(esp.evt_queue);
  esp.rx_buf = NULL;
  esp.tx_stream = NULL;
  esp.tx_mutex = esp.cmd_mutex = esp.rsp_sem = NULL;
  esp.evt_queue = NULL;
  return false;
}

void tuh_cdc_mount_cb(uint8_t idx) {
  tuh_itf_info_t itf_info = { 0 };
  tuh_cdc_itf_get_info(idx, &itf_info);

  usb_debugf("CDC%d Interface is mounted: address = %u, itf_num = %u",
	     idx, itf_info.daddr, itf_info.desc.bInterfaceNumber);

  cdc_line_coding_t line_coding = { 0 };
  if (tuh_cdc_get_line_coding_local(idx, &line_coding))
    usb_debugf("  Baudrate: %" PRIu32 ", Stop Bits : %u, Parity: %u, Data Width: %u",
	       line_coding.bit_rate, line_coding.stop_bits, line_coding.parity, line_coding.data_bits);

  if(esp.idx >= 0) {
    usb_debugf("Ignoring additional serial device");
    return;
  }

  if(!esp_init()) return;

  // line coding and DTR/RTS (both asserted: no reset of the ESP32) have
  // been set during enumeration, see tusb_config.h
  esp.baud = ESP_BAUD_DEFAULT;
  esp.baud_req = 0;
  esp.last_rx = xTaskGetTickCount();
  esp.rx_len = 0;
  esp.rx_esc = esp.rx_bad = false;
  esp.reset_state = 0;
  xStreamBufferReset(esp.tx_stream);
  esp.idx = idx;

  esp_event_t ev = { .type = ESP_EV_MOUNT };
  xQueueSend(esp.evt_queue, &ev, 0);
}

void tuh_cdc_umount_cb(uint8_t idx) {
  tuh_itf_info_t itf_info = { 0 };
  tuh_cdc_itf_get_info(idx, &itf_info);

  usb_debugf("CDC Interface is unmounted: address = %u, itf_num = %u",
	     itf_info.daddr, itf_info.desc.bInterfaceNumber);

  if(idx != esp.idx) return;
  esp.idx = -1;
  esp.reset_state = 0;

  // release a task waiting for an answer
  bool waiting = false;
  taskENTER_CRITICAL();
  if(esp.rsp_tag >= 0) {
    esp.rsp_tag = -1;
    esp.rsp_status = ESP_ST_GONE;
    esp.rsp_len = 0;
    waiting = true;
  }
  taskEXIT_CRITICAL();
  if(waiting) xSemaphoreGive(esp.rsp_sem);

  esp_event_t ev = { .type = ESP_EV_UMOUNT };
  xQueueSend(esp.evt_queue, &ev, 0);
}

/* --------------- interface for the generic wifi functions -------------- */

static void esp_wifi_scan(void) {
  debugf("ESP: Performing scan");
  at_wifi_puts("Scanning...\r\n");
  if(!esp_scan(NULL))
    at_wifi_puts("Scan failed\r\n");
}

static char esp_wifi_scan_start(mcu_hw_wifi_scan_cb_func cb) {
  // the scan takes seconds, the esp_wifi task runs it
  esp.scan_cb = cb;
  esp_event_t ev = { .type = ESP_EV_SCAN };
  return (xQueueSend(esp.evt_queue, &ev, 0) == pdTRUE) ? 0 : -1;
}

static bool esp_wifi_connect(char *ssid, char *key) {
  debugf("ESP: connect to %s", ssid);
  at_wifi_puts("Connecting...");

  // the ESP32 drops an existing link first, so wait for a new LINK_UP
  uint32_t link_ups = esp.link_ups;
  bool ok = (esp_connect_start(ssid, key) == ESP_ST_OK);
  for(int i=0; ok && esp.link_ups == link_ups && i<300; i++) {
    if(esp.idx < 0) ok = false;
    else vTaskDelay(pdMS_TO_TICKS(100));
  }

  if(ok && esp.link_ups != link_ups) {
    at_wifi_puts("\r\nConnected\r\n");
    return true;
  }

  debugf("ESP: connect failed");
  // the ESP32 keeps trying in the background otherwise
  esp_disconnect();
  at_wifi_puts("\r\nConnection failed!\r\n");
  return false;
}

#else // CFG_TUH_CDC
static inline bool esp_active(void) { return false; }
static void esp_wifi_scan(void) { }
static char esp_wifi_scan_start(__attribute__((unused)) mcu_hw_wifi_scan_cb_func cb) { return -1; }
static bool esp_wifi_connect(__attribute__((unused)) char *ssid, __attribute__((unused)) char *key) { return false; }
#endif

/* ========================================================================= */
/* ======                              WiFi                           ====== */
/* ========================================================================= */

#ifndef ENABLE_WIFI
// without onboard wifi only an esp_wifi adapter on USB provides wifi
void mcu_hw_wifi_scan(void) {
  if(esp_active()) { esp_wifi_scan(); return; }
  at_wifi_puts("WiFi not available\r\n");
}
bool mcu_hw_wifi_connect(char *ssid, char *key) {
  if(esp_active()) return esp_wifi_connect(ssid, key);
  at_wifi_puts("WiFi not available\r\n");
  return true;
}
char mcu_hw_wifi_scan_start(mcu_hw_wifi_scan_cb_func cb) {
  return esp_active() ? esp_wifi_scan_start(cb) : -1;
}
#else
#include "pico/cyw43_arch.h"

// The LED hangs on the cyw43 chip, and writing it needs the cyw43 lock, which
// other work can hold for a while. So the timer only sets the state, and the
// cyw43 context writes it: the timer task never waits for that lock.
static volatile bool led_state_w;   // the state the next write sets

static void led_write_w(__attribute__((unused)) async_context_t *context,
                        __attribute__((unused)) async_when_pending_worker_t *worker) {
  cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, led_state_w);   // runs in the cyw43 context
}

static async_when_pending_worker_t led_worker_w = { .do_work = led_write_w };

static void led_timer_w(__attribute__((unused)) TimerHandle_t pxTimer) {
  static char state = 0;
  switch(inifile_config_get_int("system", "led", DEFAULT_LED_MODE)) {
  case 0:    
    led_state_w = state & 1;   // blink
    break;
  case 1:    
    led_state_w = 1;
    break;
  case 2:    
    led_state_w = 0;
    break;
  }
  // never blocks, the write follows when the cyw43 context is free
  async_context_set_work_pending(cyw43_arch_async_context(), &led_worker_w);
    
  state = !state;
}

// Sets a 32-bit setting (iovar) of the WiFi chip: the name with its NUL, then the value
// in little endian.
static int wifi_set_iovar_u32(const char *name, uint32_t val) {
  uint8_t buf[32];
  size_t len = strlen(name) + 1;
  if(len + 4 > sizeof(buf)) return -1;
  memcpy(buf, name, len);
  for(int i=0;i<4;i++) buf[len+i] = (val >> (8*i)) & 0xff;
  return cyw43_ioctl(&cyw43_state, CYW43_IOCTL_SET_VAR, len + 4, buf, CYW43_ITF_STA);
}

void mcu_hw_wifi_init(void) {
#ifdef PICO_RP2350
  debugf("Detected Pico2-W");
#else
  debugf("Detected Pico-W");
#endif

  if(cyw43_arch_init_with_country(CYW43_COUNTRY_GERMANY)) {
    debugf("WiFi failed to initialise");
    return;
  }
  
  debugf("WiFi initialised");
  network_status |= (NETWORK_STATUS_TCPIP_INIT | NETWORK_STATUS_WIFI);

  sntp_servermode_dhcp(!inifile_config_has("ntp", "ip"));
  
  cyw43_arch_enable_sta_mode();
  debugf("STA mode enabled");

  cyw43_wifi_pm(&cyw43_state, CYW43_PERFORMANCE_PM);

  // After a reset the access point may still hold the old association. Some (seen on a
  // Qualcomm based one) then drop the first authentication while they clear it. Phones send
  // it again within 200 ms. The chip does the same once it may retry the join (default 0).
  if(wifi_set_iovar_u32("assoc_retry_max", 3))
    debugf("WiFi: assoc_retry_max not set");

  // the LED timer hands its writes to the cyw43 context, see led_timer_w()
  async_context_add_when_pending_worker(cyw43_arch_async_context(), &led_worker_w);
  TimerHandle_t led_timer_handle =
    xTimerCreate("LED timer (W)", pdMS_TO_TICKS(200), pdTRUE,
		 NULL, led_timer_w);
  xTimerStart(led_timer_handle, 0);

  netif_set_status_callback(netif_default, netif_status_callback);

#ifdef ENABLE_BLUETOOTH
  // bluetooth needs nothing from config.ini, start it right away
  bluetooth_init();
#endif

  // after a cold start com_task reads config.ini only once the FPGA
  // is up, so wait for it before deciding whether to connect. Without
  // an FPGA it waits until com_task detects one and restarts
  if(!inifile_config_is_read()) {
    debugf("WiFi: waiting for the configuration from the card");
    inifile_config_wait();
    debugf("WiFi: configuration is available");
  }

  // connect to wifi immediately if configured through config file. An
  // esp_wifi adapter on USB does that by itself
  if(esp_active())
    debugf("WiFi: esp_wifi adapter is used instead");
  else if(inifile_config_has("wifi", "ssid") && inifile_config_has("wifi", "pass")) {
    network_status |= NETWORK_STATUS_WIFI_AUTO;

    debugf("Connecting to WiFi '%s'", inifile_config_get_str("wifi", "ssid"));

    if(!mcu_hw_wifi_connect(inifile_config_get_str("wifi", "ssid"),
			    inifile_config_get_str("wifi", "pass"))) {
      debugf("failed");      
      network_status &= ~NETWORK_STATUS_WIFI_AUTO;
    }
  } else
    debugf("No WiFi setup");

  //  ntp_setup(NULL);
  
#ifdef ENABLE_BLUETOOTH
  // this will actually never return. But that is no problem
  // as this task is only needed for wifi init
  bluetooth_run();
#endif
}

static const char *auth_mode_str(int authmode) {
  static const struct { int mode; char *str; } mode_str[] = {
    { 0, "OPEN" },
    { 1, "WEP"  },
    { 2, "WPA2 PSK"  },
    { 3, "WPA WPA2 PSK"  },
    { 4, "WPA PSK"  },
    { 5, "ENTERPRISE"  },
    { 6, "WPA3 PSK"  },
    { 7, "WPA2 WPA3 PSK"  },
    { -1, "<unknown>" }
  };

  int i;
  for(i=0;mode_str[i].mode != -1;i++)
    if(mode_str[i].mode == authmode)
      return mode_str[i].str;

  return mode_str[i].str;
}

static mcu_hw_wifi_scan_cb_func wifi_scan_cb = NULL;
static int scan_result(__attribute__((unused)) void *env, const cyw43_ev_scan_result_t *result) {
  if (result) {
    char str[74];
    // the ssid comes with its length and is not terminated when it
    // fills all 32 bytes
    int ssid_len = result->ssid_len < sizeof(result->ssid) ?
      result->ssid_len : sizeof(result->ssid);
    
    debugf("ssid: %.*s rssi: %d chan: %d sec: %u",
	   ssid_len, result->ssid, result->rssi, result->channel,
	   result->auth_mode);

    if(wifi_scan_cb) {
      // allocate reply. It's up to the callee to free this
      mcu_hw_scan_result_t *res = pvPortMalloc(sizeof(mcu_hw_scan_result_t));
      char *ssid = pvPortMalloc(ssid_len+1);
      memcpy(ssid, result->ssid, ssid_len);
      ssid[ssid_len] = '\0';
      res->ssid = ssid;
      res->next = NULL;
			       
      wifi_scan_cb(res);
    } else {     
      snprintf(str, sizeof(str), "SSID %.*s, RSSI %d, CH %d, %s\r\n",
	       ssid_len, result->ssid, result->rssi, result->channel,
	       auth_mode_str(result->auth_mode));
      
      at_wifi_puts(str);
    }
  }
  return 0;
}

char mcu_hw_wifi_scan_start(mcu_hw_wifi_scan_cb_func cb) {
  if(esp_active()) return esp_wifi_scan_start(cb);

  cyw43_wifi_scan_options_t scan_options = {0};
  wifi_scan_cb = cb;
  int err = cyw43_wifi_scan(&cyw43_state, &scan_options, NULL, scan_result);
  if(err) {
    debugf("Scan failed");
    return -1;
  }
  return 0;
}

static bool wifi_available(void) {
  // refuse to scan wifi stack has not been initialized or it's
  // not a wifi setup (but usb ethernet)
  if(!(network_status & NETWORK_STATUS_TCPIP_INIT) ||
     !(network_status & NETWORK_STATUS_WIFI)) {

    if(!(network_status & NETWORK_STATUS_TCPIP_INIT)) {
      debugf("Ignoring WiFi command since TCP stack is not initialized");
      at_wifi_puts("TCPIP not available\r\n");
    } else if(!(network_status & NETWORK_STATUS_WIFI)) {
      debugf("Ignoring WiFi command since network hardware is not wifi");
      at_wifi_puts("WiFi not available\r\n");
    }    
    return false;
  }  
  return true;
}

void mcu_hw_wifi_scan(void) {
  if(esp_active()) { esp_wifi_scan(); return; }
  if(!wifi_available()) return;
  
  debugf("WiFi: Performing scan");

  cyw43_wifi_scan_options_t scan_options = {0};
  wifi_scan_cb = NULL;
  int err = cyw43_wifi_scan(&cyw43_state, &scan_options, NULL, scan_result);
  if(err) {
    at_wifi_puts("Scan failed\r\n");
    return;
  }

  at_wifi_puts("Scanning...\r\n");  

  while(cyw43_wifi_scan_active(&cyw43_state))
    vTaskDelay(pdMS_TO_TICKS(10));
}

// Joins and waits for the link, a replacement for cyw43_arch_wifi_connect_timeout_ms().
// When the chip retries a failed authentication (assoc_retry_max), the driver reports the
// failure for a few milliseconds before the retry succeeds, and the SDK function takes that
// as final. Here a failure counts only once it has held for a second. Returns PICO_OK or a
// PICO_ERROR_* code like the SDK function.
static int wifi_join(const char *ssid, const char *key, uint32_t timeout_ms) {
  // start the join, the chip and the driver work on it in the background
  int err = cyw43_arch_wifi_connect_async(ssid, key, CYW43_AUTH_WPA2_AES_PSK);
  if(err) return err;

  TickType_t start = xTaskGetTickCount(), fail_since = 0;
  bool failing = false;            // the link status has been negative since fail_since
  for(;;) {
    // the driver's view of the join, polled every 10 ms
    int status = cyw43_tcpip_link_status(&cyw43_state, CYW43_ITF_STA);
    TickType_t now = xTaskGetTickCount();

    // joined, keys exchanged and an IP address from DHCP: done
    if(status == CYW43_LINK_UP)
      return PICO_OK;

    if(status == CYW43_LINK_NONET) {
      // no access point with this SSID found (out of range or not up yet): start the
      // join again, as the SDK function does
      failing = false;
      err = cyw43_arch_wifi_connect_async(ssid, key, CYW43_AUTH_WPA2_AES_PSK);
      if(err) return err;
    } else if(status < 0) {
      // BADAUTH or FAIL. After an unanswered authentication the driver shows BADAUTH while
      // the chip already sends the authentication again, and a good answer turns the state
      // back to joining. Only a failure that lasts for a second is final, e.g. FAIL once
      // the chip has given up.
      if(!failing) { failing = true; fail_since = now; }
      else if(now - fail_since >= pdMS_TO_TICKS(1000))
        return status == CYW43_LINK_BADAUTH ? PICO_ERROR_BADAUTH : PICO_ERROR_CONNECT_FAILED;
    } else
      failing = false;             // still joining, or joined and waiting for DHCP

    // no link within the time limit, e.g. a wrong key: the driver keeps joining and
    // reports no failure state for that
    if(now - start >= pdMS_TO_TICKS(timeout_ms))
      return PICO_ERROR_TIMEOUT;
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

// The cyw43 driver always starts DHCP on the STA interface. Apply the
// [NETWORK] section of config.ini the same way netif_up() does for usb ethernet.
static void wifi_apply_network_config(void) {
  if(inifile_config_get_int("network", "mode", 1) == 1) return;  // dhcp (default)

  ip_addr_t ipaddr, netmask, gw;
  ip_addr_set_ip4_u32(&ipaddr, htonl(inifile_config_get_ip("network", "ip", 0xc0a80002)));
  ip_addr_set_ip4_u32(&netmask, htonl(inifile_config_get_ip("network", "mask", 0xffffff00)));
  ip_addr_set_ip4_u32(&gw, htonl(inifile_config_get_ip("network", "gw", 0xc0a80001)));

  struct netif *netif = &cyw43_state.netif[CYW43_ITF_STA];
  cyw43_arch_lwip_begin();
  dhcp_stop(netif);
  netif_set_addr(netif, ip_2_ip4(&ipaddr), ip_2_ip4(&netmask), ip_2_ip4(&gw));
  netif_set_static_dns();
  cyw43_arch_lwip_end();
  debugf("WiFi: static ip %s", ip4addr_ntoa(netif_ip4_addr(netif)));
}

bool mcu_hw_wifi_connect(char *ssid, char *key) {
  if(esp_active()) return esp_wifi_connect(ssid, key);
  if(!wifi_available()) return false;

  wifi_apply_network_config();

  debugf("WiFI: connect to %s/%s", ssid, key);
  
  if(!(network_status & NETWORK_STATUS_WIFI_AUTO))
    at_wifi_puts("Connecting...");
  
  int err = wifi_join(ssid, key, 30000);
  if(err) {
    debugf("WiFI: connect failed, error %d", err);
    // the chip keeps rejoining in the background otherwise (wrong key: every few seconds)
    cyw43_wifi_leave(&cyw43_state, CYW43_ITF_STA);
    if(!(network_status & NETWORK_STATUS_WIFI_AUTO))
      at_wifi_puts("\r\nConnection failed!\r\n");

    return false;
  } else {
    if(!(network_status & NETWORK_STATUS_WIFI_AUTO))
      at_wifi_puts("\r\nConnected\r\n");
    
    network_status |= NETWORK_STATUS_UP;
  }
  return true;
}
#endif

#include "lwip/dns.h"
#include "lwip/pbuf.h"
#include "lwip/tcp.h"

static bool network_available(void) {
  // refuse to scan wifi stack has not been initialized or it's
  // not a wifi setup (but usb ethernet)
  if(!(network_status & NETWORK_STATUS_TCPIP_INIT) ||
     !(network_status & NETWORK_STATUS_UP)) {

    if(!(network_status & NETWORK_STATUS_TCPIP_INIT)) {
      debugf("Ignoring command since TCP stack is not initialized");
      at_wifi_puts("TCPIP not available\r\n");
    } else if(!(network_status & NETWORK_STATUS_UP)) {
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
    debugf("connect failed %d\n", err);
    return ERR_OK;
  }
  
  debugf("Connected");
  at_wifi_puts("Connected\r\n");
  network_status |= NETWORK_STATUS_TCP_CONNECTED;
  return ERR_OK;
}

// when using irq driven wifi, the tcp socket interface needs to be protected
// by a semaphore
static inline void lwip_check(void) {
  if(network_status & NETWORK_STATUS_WIFI)
    cyw43_arch_lwip_check();
}

// The cyw43 wifi and the esp_wifi adapter need the tcpip core lock for calls
// from outside of lwip callbacks. The lock is recursive, so this may also be
// used from within callbacks. For the cyw43 it is the same lock as
// cyw43_arch_lwip_begin() takes. lwip_begin() returns whether it locked, as
// the network setup may change until lwip_end() (e.g. adapter unplugged).
static inline bool lwip_begin(void) {
  if(!(network_status & (NETWORK_STATUS_WIFI | NETWORK_STATUS_ESP)))
    return false;

  LOCK_TCPIP_CORE();
  return true;
}

static inline void lwip_end(bool locked) {
  if(locked) UNLOCK_TCPIP_CORE();
}

static void mcu_tcp_err(__attribute__((unused)) void *arg, err_t err) {
  if( err == ERR_RST) {
    debugf("tcp connection reset");
    at_wifi_puts("\r\nNO CARRIER\r\n");
    network_status &= ~NETWORK_STATUS_TCP_CONNECTED;
  } else if (err == ERR_ABRT) {
    debugf("err abort");
    at_wifi_puts("Connection failed\r\n");
    network_status &= ~NETWORK_STATUS_TCP_CONNECTED;
  } else {
    debugf("tcp_err %d", err);
  }
}

err_t mcu_tcp_recv(__attribute__((unused)) void *arg, struct tcp_pcb *tpcb, struct pbuf *p, __attribute__((unused)) err_t err) {
  if (!p) {
    debugf("No data, disconnected?");
    at_wifi_puts("\r\nNO CARRIER\r\n");
    network_status &= ~NETWORK_STATUS_TCP_CONNECTED;
    return ERR_OK;
  }

  // this method is callback from lwIP, so cyw43_arch_lwip_begin is not required, however you
  // can use this method to cause an assertion in debug mode, if this method is called when
  // cyw43_arch_lwip_begin IS needed
  lwip_check();
  if (p->tot_len > 0) {
    // debugf("recv %d err %d", p->tot_len, err);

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
  bool locked = lwip_begin();
  tcp_pcb = tcp_new_ip_type(IP_GET_TYPE(ipaddr));
  if (!tcp_pcb) {
    lwip_end(locked);
    debugf("Unable to create pcb");
    at_wifi_puts("Connection failed!\r\n");
    return;
  }

  tcp_recv(tcp_pcb, mcu_tcp_recv);
  tcp_err(tcp_pcb, mcu_tcp_err);

  err_t err = tcp_connect(tcp_pcb, ipaddr, port, mcu_tcp_connected);
  lwip_end(locked);

  if(err) {
    debugf("tcp_connect() failed"); 
    at_wifi_puts("Connection failed!\r\n");
  }
}

void mcu_hw_tcp_disconnect(void) {
  if(!network_available()) return;
  
  if(!(network_status & NETWORK_STATUS_TCP_CONNECTED))
    at_wifi_puts("Not connected!\r\n");
  else {
    bool locked = lwip_begin();
    tcp_close(tcp_pcb);
    lwip_end(locked);
  }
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
  
  bool locked = lwip_begin();
  int err = dns_gethostbyname(host, &address, dns_found, &lport);
  lwip_end(locked);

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
    bool locked = lwip_begin();
    err_t err = tcp_write(tcp_pcb, &byte, 1, TCP_WRITE_FLAG_COPY);
    lwip_end(locked);
    if (err != ERR_OK) debugf("Failed to write data %d", err);

    return true;
  }
    
  return false;  // data has not been processed (we are not connected)
}
void mcu_hw_wifi_drop(void) {
  
  // Leave the access point before the restart (core switch, reset from the menu), else it
  // still holds the association and drops the first authentication after the restart. The
  // short wait lets the chip send the disassociation.
  if((network_status & NETWORK_STATUS_WIFI) && (network_status & NETWORK_STATUS_UP)) {
    cyw43_wifi_leave(&cyw43_state, CYW43_ITF_STA);
    busy_wait_ms(50);
  }
}
