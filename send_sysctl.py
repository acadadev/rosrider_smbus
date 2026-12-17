#!/usr/bin/env python

# Copyright (c) 2026 ACADA Robotics
# Author: Can Altineller <can@acada.dev>

import sys
import string
from smbus2 import SMBus

DEVICE_ADDR = 0x3c
SYS_CTL = 0x04
SYSCTL_CODE_DFU = 0x0D
DFU_KEY = [ord('D'), ord('F'), ord('U')]   # the firmware ignores 0x0D without this key in payload bytes 0..2

def is_hex(s):
    try:
        int(s, 16)
        return True
    except ValueError:
        return False

with SMBus(1) as bus:

   if len(sys.argv) != 2:
       print('incorrect arguments')
       print('SYSCTL_CODE_RESET 0x01')
       print('SYSCTL_CODE_SOFTRESET 0x02')
       print('SYSCTL_CODE_ENCODER_RESET 0x04')
       print('SYSCTL_CODE_HIBERNATE 0x05')
       print('SYSCTL_CODE_PRINT_PARAMETERS 0x06')
       print('SYSCTL_CODE_PRINT_STATUS 0x07')
       print('SYSCTL_CODE_DFU 0x0D')
       print('SYSCTL_CODE_DIR_LEFT_FWD 0x30')
       print('SYSCTL_CODE_DIR_LEFT_REV 0x31')
       print('SYSCTL_CODE_DIR_RIGHT_FWD 0x32')
       print('SYSCTL_CODE_DIR_RIGHT_REV 0x33')
       print('SYSCTL_CODE_DIR_BOTH_FWD 0x34')
       print('SYSCTL_CODE_DIR_BOTH_REV 0x35')
       print('SYSCTL_CODE_MODE1_ON 0x40')
       print('SYSCTL_CODE_MODE1_OFF 0x41')
       print('SYSCTL_CODE_MODE2_ON 0x42')
       print('SYSCTL_CODE_MODE2_OFF 0x43')
       print('SYSCTL_CODE_AUX_ON 0x50')
       print('SYSCTL_CODE_AUX_OFF 0x51')
       print('SYSCTL_CODE_FACTORY_DEFAULTS 0x99')
       print('SYSCTL_CODE_PRINT_RTC 0xAA')
       print('SYSCTL_CODE_ADC_START 0xE0 (MOTORSCOPE build)')
       print('SYSCTL_CODE_ADC_STOP 0xE1 (MOTORSCOPE build)')
       exit(0)

   if not sys.argv[1].startswith('0x') and is_hex(sys.argv[1]):
      print('Incorrect command')
      exit(0)

   command = int(sys.argv[1], 16)
   if command > 0xFF:
      print('Incorrect command')
      exit(0)

   try:
      # 0x04 is sys_ctl address
      key = DFU_KEY if command == SYSCTL_CODE_DFU else [0, 0, 0]
      bus.write_i2c_block_data(DEVICE_ADDR, SYS_CTL, key + [command])
   except IOError as e:
      print('IOError: %s' % e)

