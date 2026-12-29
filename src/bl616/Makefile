# Makefile for the MiSTeryNano firmware

COMX?=/dev/m0s_debugger
BAUDRATE?=2000000

SDK_DEMO_PATH ?= $(abspath .)
BL_SDK_BASE ?= $(abspath  ./../../../..)

CHIP ?= bl616
BOARD ?= bl616dk
TANG_BOARD ?= m0sdock
CROSS_COMPILE ?= riscv64-unknown-elf-
cmake_definition+=-DTANG_BOARD=$(TANG_BOARD)

ifneq ($(filter mini20k_bl618 m0sdock console60k mega60k,$(TANG_BOARD)),)
CONFIG_WIFI6 ?= y
else
CONFIG_WIFI6 ?= n
endif

ifeq ($(TANG_BOARD),mini20k_bl618)
CONFIG_PSRAM ?= y
else
CONFIG_PSRAM ?= n
endif

include $(BL_SDK_BASE)/project.build

