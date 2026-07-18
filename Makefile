# Makefile for MPU6050 Display ESP32 Project
# Uses ESP-IDF v6.0

SHELL := /bin/bash
IDF_ENV = . ~/.espressif/v6.0/esp-idf/export.sh &&

.PHONY: help all build flash monitor clean fullclean menuconfig

help:
	@echo "MPU6050 Display - ESP32 Build Targets"
	@echo "  make build      - Compile the project"
	@echo "  make flash      - Build and flash to ESP32 at /dev/ttyUSB0"
	@echo "  make monitor    - Connect to serial monitor"
	@echo "  make menuconfig - Configure ESP-IDF options"
	@echo "  make clean      - Remove build artifacts"
	@echo "  make fullclean  - Remove all build files and reconfigure"

all: build

build:
	$(IDF_ENV) idf.py build

flash:
	$(IDF_ENV) idf.py -p /dev/ttyUSB0 flash

monitor:
	$(IDF_ENV) idf.py monitor

menuconfig:
	$(IDF_ENV) idf.py menuconfig

clean:
	$(IDF_ENV) idf.py clean

fullclean:
	$(IDF_ENV) idf.py fullclean
