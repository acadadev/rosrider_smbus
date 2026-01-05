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

EEPROM_WRITE_BOOL = 0x0E

PARAMS_DESC = [
   'AUTO_SYNC 0',
   'ADC_SYNC 1',
   'CASCADED 2',
   'AUTO_BIAS 3',
   'ADC_MULTIPHASE 4',
   'ADC_BIPHASE 5',
   'OUTER_FEEDFORWARD 6',
   'OUTER_SCV 7',
   'VOLTAGE_FILTER 8',
   'AUTO_BRAKE 9',
   'BEMF_USE_OMEGA_FILTER 10',
   'CROSS_COUPLED_CONTROL 11',
   'PID_USE_OMEGA_FILTER 12',
   'SCV_USE_OMEGA_FILTER 13',
   'CURRENT_OMEGA_FILTER 14'
]

def print_usage():
    print('Incorrect arguments: INDEX boolVALUE')
    for desc in PARAMS_DESC:
        print(desc)

def t_or_f(arg):
    ua = str(arg).upper()
    if 'TRUE'.startswith(ua):
        return True
    elif 'FALSE'.startswith(ua):
        return False
    else:
        raise ValueError(f"Unknown boolVALUE {arg}")

def main():

    if len(sys.argv) < 3:
        print_usage()
        sys.exit(1)

    try:
        fp_idx = int(sys.argv[1], 0)
        bool_value = t_or_f(sys.argv[2])
        int_value = 1 if bool_value else 0

        # Data packet: [fp_idx, 0, 0, int_value, CHECKSUM]
        packet = bytearray([fp_idx, 0, 0])
        packet.extend(struct.pack("<i", int_value))  # little-endian 4 int

        hash_obj = crc8.crc8()
        hash_obj.update(packet)
        calculated_checksum = int(hash_obj.hexdigest(), 16)
        packet.append(calculated_checksum)

        try:
            with SMBus(1) as bus:
                bus.write_i2c_block_data(DEVICE_ADDR, EEPROM_WRITE_BOOL, list(packet))
                result = bus.read_i2c_block_data(DEVICE_ADDR, 0xB0, 4)
                if result[0] == EEPROM_WRITE_BOOL:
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

    except ValueError as e:
        print('Error: INDEX must be INTEGER and boolVALUE must be TRUE or FALSE')
        sys.exit(1)

if __name__ == "__main__":
    main()