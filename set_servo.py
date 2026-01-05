#!/usr/bin/env python

# Copyright (c) 2026 ACADA Robotics
# Author: Can Altineller <can@acada.dev>

DEVICE_ADDR = 0x3c
SET_SERVO = 0x07

from smbus2 import SMBus
import struct
import time
import sys

with SMBus(1) as bus:

    if len(sys.argv) != 3:
        print('Incorrect arguments')
        exit(0)

    # TODO: TEST

    servo_left = int(sys.argv[1])
    servo_right = int(sys.argv[2])

    array_left = list(bytearray(struct.pack('>h', servo_left)))
    array_right = list(bytearray(struct.pack('>h', servo_right)))

    #if(servo_left < 0):
    #    array_left[0] |= 0x80
    #if(servo_right < 0):
    #    array_right[0] |= 0x80

    send_array = array_left + array_right

    # 0x07 is SET_SERVO
    try:
        bus.write_i2c_block_data(DEVICE_ADDR, SET_SERVO, send_array)
        print('Servo commands SENT');
    except IOError as e:
        print('IOError: %s' % e)
