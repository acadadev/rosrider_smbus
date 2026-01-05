#!/usr/bin/env python

DEVICE_ADDR = 0x3c
MOTOR_COMMAND = 0x01

from smbus2 import SMBus
import struct
import time
import sys

with SMBus(1) as bus:

    if len(sys.argv) != 3:
        print('Incorrect arguments: PWM_LEFT PWM_RIGHT')
        exit(0)

    pwm_left = int(sys.argv[1])
    pwm_right = int(sys.argv[2])

    array_left = list(bytearray(struct.pack(">h", abs(pwm_left))))
    array_right = list(bytearray(struct.pack(">h", abs(pwm_right))))

    if pwm_left < 0:
        array_left[0] |= 0x80

    if pwm_right < 0:
        array_right[0] |= 0x80

    send_array = array_left + array_right

    while 1:
        try:
            bus.write_i2c_block_data(DEVICE_ADDR, MOTOR_COMMAND, send_array)
            time.sleep(0.01)
        except IOError as e:
            print('IOError: %s' % e)
