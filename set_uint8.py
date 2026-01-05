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

EEPROM_WRITE_UINT8 = 0x0A

PARAMS_DESC = [
    'CONFIG_FLAGS 0',
    'UPDATE_RATE 1',
    'PWM_DIV 2',
    'DRIVE_MODE 3',
    'MONITOR_RATE 4',
    'ALLOWED_SKIP 5',
    'I2C_ADDRESS 6',
    'OUTPUT_FILTER_TYPE 7',
    'INNER_FILTER_TYPE 8',
    'CS_WAVEFORM_DIVIDER 9',
    'CURRENT_FILTER_TYPE 10',
    'SYNC_INTERVAL 11'
]

def print_usage():
    print('Incorrect arguments: INDEX uint8VALUE')
    for desc in PARAMS_DESC:
        print(desc)

def main():
    if len(sys.argv) < 3:
        print_usage()
        sys.exit(1)

    try:

        fp_idx = int(sys.argv[1], 0)
        uint8_value = int(sys.argv[2], 0)

        # Data packet
        packet = bytearray([fp_idx, 0, 0])
        packet.extend(struct.pack("<I", uint8_value))  # Little-endian 4 bytes

        hash_obj = crc8.crc8()
        hash_obj.update(packet)
        calculated_checksum = int(hash_obj.hexdigest(), 16)
        packet.append(calculated_checksum)

        try:
            with SMBus(1) as bus:
                bus.write_i2c_block_data(DEVICE_ADDR, EEPROM_WRITE_UINT8, list(packet))
                result = bus.read_i2c_block_data(DEVICE_ADDR, 0xB0, 4)
                if result[0] == EEPROM_WRITE_UINT8:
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
        print('Error: INDEX must be INTEGER and uint8VALUE must be integer')
        sys.exit(1)

if __name__ == "__main__":
    main()
