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

EEPROM_WRITE_FLOAT = 0x0F

PARAMS_DESC = [
    'GEAR_RATIO 0',
    'WHEEL_DIA 1',
    'BASE_WIDTH 2',
    'MAIN_AMP_LIMIT 3',
    'BAT_VOLTS_HIGH 4',
    'BAT_VOLTS_LOW 5',
    'MAX_RPM 6',
    'LEFT_AMP_LIMIT 7',
    'RIGHT_AMP_LIMIT 8',
    'LEFT_KP 9',
    'LEFT_KI 10',
    'LEFT_KD 11',
    'RIGHT_KP 12',
    'RIGHT_KI 13',
    'RIGHT_KD 14',
    'TRIM_GAIN 15',
    'TRIM_CONSTANT 16',
    'TRIM_MOTOR_K 17',
    'CURRENT_KP 18',
    'CURRENT_KI 19',
    'CURRENT_MULTIPLIER_LEFT 20',
    'CURRENT_MULTIPLIER_RIGHT 21',
    'KB 22',
    'R_ARM 23',
    'K_FF_VEL 24',
    'K_FF_ACCEL 25',
    'STATIC_KICK 26',
    'COULOMB_RUN 27',
    'STRIBECK_WIDTH 28',
    'VISCOUS_FRICTION 29',
    'VISCOUS_FRICTION_LIMIT 30',
    'EB_FF_LIMIT 31',
    'LEFT_KT 32',
    'RIGHT_KT 33',
    'CROSS_KP 34',
    'CROSS_K_LEFT 35',
    'CROSS_K_RIGHT 36',
    'SCV_OMEGA_THRESHOLD 37',
    'SCV_LATCH_THRESHOLD 38',
    'CURRENT_OMEGA_K_LEFT 39',
    'CURRENT_OMEGA_K_RIGHT 40',
    'BAT_VOLTS_CUTOFF 41'
]

def print_usage():
    print('Incorrect arguments: INDEX floatVALUE')
    for desc in PARAMS_DESC:
        print(desc)

def main():

    if len(sys.argv) < 3:
        print_usage()
        sys.exit(1)

    try:
        fp_idx = int(sys.argv[1], 0)
        float_value = float(sys.argv[2])

        # Data packet: [fp_idx, 0, 0, float_value, CHECKSUM]
        packet = bytearray([fp_idx, 0, 0])
        packet.extend(struct.pack('<f', float_value))  # Little-endian float

        hash_obj = crc8.crc8()
        hash_obj.update(packet)
        calculated_checksum = int(hash_obj.hexdigest(), 16)
        packet.append(calculated_checksum)

        try:
            with SMBus(1) as bus:
                bus.write_i2c_block_data(DEVICE_ADDR, EEPROM_WRITE_FLOAT, list(packet))
                result = bus.read_i2c_block_data(DEVICE_ADDR, 0xB0, 4)
                if result[0] == EEPROM_WRITE_FLOAT:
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
        print('Error: INDEX must be INTEGER and floatVALUE must be FLOAT')
        sys.exit(1)

if __name__ == '__main__':
    main()