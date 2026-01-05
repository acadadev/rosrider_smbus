#!/usr/bin/env python3

# Copyright (c) 2026 ACADA Robotics
# Author: Can Altineller <can@acada.dev>

from smbus2 import SMBus
import struct
import sys
import crc8

DEVICE_ADDR = 0x3C

UPDATE_SUCCESS = 0x00
UPDATE_UNCHANGED = 0x10
UPDATE_WR_ERROR = 0x21
UPDATE_CHECKSUM = 0x22
UPDATE_DENIED = 0x30
UPDATE_FP_ERROR = 0x40
UPDATE_REBOOT = 0x80

EEPROM_WRITE_INT16 = 0x0D

PARAMS_DESC = [
    'LEFT_FORWARD_DEADZONE 0',
    'LEFT_REVERSE_DEADZONE 1',
    'RIGHT_FORWARD_DEADZONE 2',
    'RIGHT_REVERSE_DEADZONE 3',
    'CS_LEFT_OFFSET 4',
    'CS_RIGHT_OFFSET 5'
]

def print_usage():
    print('Incorrect arguments: index int16VALUE')
    for desc in PARAMS_DESC:
        print(desc)

def main():

    if len(sys.argv) < 3:
        print_usage()
        sys.exit(1)

    try:
        fp_idx = int(sys.argv[1], 0)
        int16_value = int(sys.argv[2], 0)

        # Data packet: [fp_idx, 0, 0, int16VALUE (4 bytes LE), CHECKSUM]
        packet = bytearray([fp_idx, 0, 0])
        packet.extend(struct.pack("<i", int16_value))  # Little-endian 4 bytes

        hash_obj = crc8.crc8()
        hash_obj.update(packet)
        calculated_checksum = int(hash_obj.hexdigest(), 16)
        packet.append(calculated_checksum)

        try:
            with SMBus(1) as bus:
                bus.write_i2c_block_data(DEVICE_ADDR, EEPROM_WRITE_INT16, list(packet))
                result = bus.read_i2c_block_data(DEVICE_ADDR, 0xB0, 4)
                if result[0] == EEPROM_WRITE_INT16:
                    if calculated_checksum == result[2]:
                        write_result = result[3]
                        print(write_result)
                    else:
                        print(f'CALCULATED CHECKSUM FAIL: SENT {calculated_checksum}, RECV {result[2]}')
                else:
                    print(f'ASSERT FAIL: {result}')
        except IOError as e:
            print(f'IOError: {e}')
        except Exception as ex:
            print(f'Unexpected error: {ex}')

    except ValueError:
        print("Error: INDEX must be INTEGER and int16VALUE must be integer")
        sys.exit(2)

if __name__ == "__main__":
    main()