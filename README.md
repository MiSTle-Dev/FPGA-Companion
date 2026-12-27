# MiSTle FPGA Companion

[![BL616 and RP2040 / RP2350 build status](https://github.com/MiSTle-Dev/FPGA-Companion/actions/workflows/build.yml/badge.svg?branch=main)](https://github.com/MiSTle-Dev/FPGA-Companion/actions/workflows/build.yml?branch=main)

The MiSTle FPGA Companion implements support functions for FPGA-based retro
computing projects like the [MiSTeryNano
project](https://github.com/MiSTle-Dev/MiSTeryNano). While the FPGA typically
implements the hardware of the retro machine itself, the Companion uses a
microcontroller to support modern peripherals such as USB keyboards, mice,
joysticks, and gamepads (SDL mapping), SD cards, and USB LAN dongles. It also
provides an on-screen display (OSD) menu for configuring the retro machine. An
FPGA core can also be loaded from a USB memory stick or SD card for DEV20K,
DEV25K, and Console 60k/138k. A built-in FTP server allows files to be copied
to the SD card. A Telnet server is also built in, allowing clients to monitor
debug messages.

The FPGA Companion replaces the MiSTeryNano firmware that was
formerly part of the [MiSTeryNano
project](https://github.com/MiSTle-Dev/MiSTeryNano). It is also
used by the [NanoMig](https://github.com/MiSTle-Dev/nanomig),
the [NanoMac](https://github.com/MiSTle-Dev/nanomac), the
[C64Nano](https://github.com/MiSTle-Dev/C64Nano), the
[VIC20Nano](https://github.com/MiSTle-Dev/VIC20Nano), the
[A2600Nano](https://github.com/MiSTle-Dev/A2600Nano), the
[NanoApple2](https://github.com/MiSTle-Dev/NanoApple2) and the 
[C16Nano](https://github.com/MiSTle-Dev/C16Nano).

## Supported MCUs

While the MiSTeryNano was initially designed with a BL616 MCU as the
support MCU the FPGA Companion introduces more flexibility and allows
to choose from different MCUs to act as the support MCU.  From the
FPGAs perspective these behave identical although not all MCUs may
support all functions to the same extent and e.g. the ESP32 is rather
limited when it comes to USB support. The MCU is communicating via [SPI](SPI.md) interface to the FPGA.

Currently the FPGA Companion can be used with the following MCUs:

 - [M0S/BL616](https://wiki.sipeed.com/hardware/en/maixzero/m0s/m0s.html) or TANG onboard [BL616](https://en.bouffalolab.com/product/), see the [build instuctions](src/bl616), and
 - [Raspberry Pi Pico/RP2040](https://www.raspberrypi.com/documentation/microcontrollers/raspberry-pi-pico.html), see the [build instructions](src/rp2040)
 - [ESP32 S2/S3](https://www.espressif.com/en/products/socs/esp32-s2), see the [build instructions](src/esp32)

## Features and disadvantages of the different MCUs

The inital version of MiSTeryNano relied on the BL616 as a support
MCU.  Some shortcomings of that platform caused the code to be ported
to other MCUs which then may have their own advantages and
disadvantages.

### BL616

  - Pros
    - Very powerful Risc-V CPU
    - USB 2.0 highspeed host support
    - 532KB SRAM, SD-card interface
    - Built-in WIFI6 BT BLE support
    - [CherryUSB](https://github.com/cherry-embedded/CherryUSB) stack
  - Cons
    - Well-supported SDK, but a relatively small user community
    - Many Tang boards lack Wi-Fi and Bluetooth antennas; the M0S Dock is an exception

### RP2040 / RP2350

  - Pros
    - Powerful and well-supported SDK
    - Widely available and cheap
    - Fullspeed USB host support
    - [TinyUSB](https://github.com/hathach/tinyusb) stack
  - Cons
    - No built-in bluetooth and WiFi support
      - Only available via seperate modules (e.g. on Pico(W))

### ESP32-S2/S3

  - Pros
    - Powerful and well-supported SDK
    - Widely available and cheap
    - Built-in Bluetooth and WiFi
  - Cons
    - Very limited USB host support
      - Only one device (no hub)
      - USB stack complex to use

## Supported networking devices
See also: [Networking](NETWORKING.md)

| Type | Network device | BL616 | ESP32 | RP2040 / RP2350 |
|---|---|:---:|:---:|:---:|
| Built-in WiFi || ✅ ¹ | ✅ | ✅ ² |
| USB Ethernet | Asix AX88772 (e.g. D-Link DUB-E100) | ✅ | ❌ | ✅ |
| USB Ethernet | Realtek RTL8152 | ✅ | ❌ | ❌ |
| USB WiFi | [ESP-Wifi](https://github.com/MiSTle-Dev/esp_wifi) dongle ³ (ESP32-KEY) | ❌ | ❌ | ✅ |

¹ Needs an antenna. Stand-alone boards like the Sipeed M0S Dock include one, most BL616 integrated on Tang FPGA boards don't.  
² Only the `-W` variants (Pico W, Pico 2 W).  
³ Low speed USB serial device

## Related projects

You might also want to check out the following related projects:

  - [MiSTeryNano](https://github.com/MiSTle-Dev/MiSTeryNano) HDL implementation of the Atari ST home computer
  - [NanoMig](https://github.com/MiSTle-Dev/NanoMIG) HDL implementation of the Commodore Amiga home computer
  - [NanoMac](https://github.com/MiSTle-Dev/NanoMac) HDL implementation of the Apple Macintosh Plus computer
  - [C64 Nano](https://github.com/MiSTle-Dev/C64Nano) HDL implementationm of the Commodore C64 home computer
  - [VIC20 Nano](https://github.com/MiSTle-Dev/VIC20Nano) HDL implementation of the Commodore VIC20 home computer
  - [A2600 Nano](https://github.com/MiSTle-Dev/A2600Nano) HDL implementation of the Atari 2600 game console
  - [NanoApple2](https://github.com/MiSTle-Dev/NanoApple2) HDL implementation of the Apple IIe home computer
  - [C16Nano](https://github.com/MiSTle-Dev/C16Nano) HDL implementationm of the Commodore C16 Plus/4 home computer
