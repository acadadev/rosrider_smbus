# Copyright (c) 2026 Acada Robotics and Can Altineller
'''
param_write.py: send one parameter packet to the board and return its answer. Used by the set_*.py scripts.

The board works the packet out in its main loop and writes the EEPROM, so the answer is not there at once: until
then the result register reads all zeros. Reading a valid answer clears it. The answer is
[register, reboot flag, crc of the packet as the board got it, result].
'''

import time

RESULT_REGISTER = 0xB0


def write_param(bus, device, register, packet, wait_s=0.05):
    '''writes the packet and waits up to wait_s for the answer. all zeros back: the board did not answer'''
    bus.write_i2c_block_data(device, register, list(packet))
    end = time.monotonic() + wait_s
    while True:
        time.sleep(0.001)
        result = bus.read_i2c_block_data(device, RESULT_REGISTER, 4)
        if any(result) or time.monotonic() > end:
            return result
