#!/usr/bin/env bash

build_dir='.pio/build/esp32c3_supermini'

esptool.py -b 921600 --port /dev/ttyUSB0 write_flash \
  0x0     "${build_dir}/"bootloader.bin \
  0x8000  "${build_dir}/"partitions.bin \
  0xe000  "${build_dir}/"boot_app0.bin \
  0x10000 "${build_dir}/"firmware.bin

