#!/usr/bin/env python

# Copyright (c) 2026 ACADA Robotics
# Author: Can Altineller <can@acada.dev>

from smbus2 import SMBus
import crc8

STATUS_BUFFER_SIZE = 32
DEVICE_ADDR = 0x3c

def unsignedToSigned(n, byte_count):
  return int.from_bytes(n.to_bytes(byte_count, 'little', signed=False), 'little', signed=True)

def signedToUnsigned(n, byte_count):
  return int.from_bytes(n.to_bytes(byte_count, 'little', signed=True), 'little', signed=False)

with SMBus(1) as bus:

    try:
        # read status
        status = bus.read_i2c_block_data(DEVICE_ADDR, 0xA0, STATUS_BUFFER_SIZE)
        #print(status)
    except IOError as e:
        print('IOError: %s' % e)

    encoder_left = status[0] << 24 | status[1] << 16 | status[2] << 8 | status[3]
    encoder_right = status[4] << 24 | status[5] << 16 | status[6] << 8 | status[7]
    print('encoder_left: {}'.format(encoder_left))
    print('encoder_right: {}'.format(encoder_right))

    bus_current_raw = status[8] << 8 | status[9]
    bus_voltage_raw = status[10] << 8 | status[11]

    # ina219_currentDivider_mA = 10.0
    bus_current_amps = bus_current_raw / (10.0 * 1000.0) # convert to amps
    print('bus current: {} A'.format(bus_current_amps))
    bus_voltage_volts = bus_voltage_raw / 1000.0 # convert to volts
    print('bus voltage: {} V'.format(bus_voltage_volts))

    # measured signed current left, right
    cs_left_raw = int.from_bytes(status[12:14], byteorder='big', signed=True)
    cs_right_raw = int.from_bytes(status[14:16], byteorder='big', signed=True)
    print('cs raw: {}, {}'.format(cs_left_raw, cs_right_raw))

    cs_left = cs_left_raw * (6.6 / 32767.0)        # CURRENT_CONVERSION_UNSCALER
    cs_right = cs_right_raw * (6.6 / 32767.0)      #
    print('cs: {}, {}'.format(cs_left, cs_right))

    # control effort
    pwm_left = unsignedToSigned(status[16] << 8 | status[17], 2)
    pwm_right = unsignedToSigned(status[18] << 8 | status[19], 2)
    print('pwm: {}, {}'.format(pwm_left, pwm_right))

    # TODO: this is static for 20hz, 48ppr, 65:1
    ROUNDS_PER_MINUTE = (60.0 / (1.0 / 20)) / (48 * 65)

    # current rpm raw values, multiply by ROUNDS_PER_MINUTE
    rpm_left = status[20] << 8 | status[21]
    rpm_right = status[22] << 8 | status[23]
    print('rpm: {}, {}'.format(rpm_left * ROUNDS_PER_MINUTE, rpm_right * ROUNDS_PER_MINUTE))

    # encoder dir values
    enc_dir_left = (status[24] & 0x03) - 1
    enc_dir_right = ((status[24] & 0x30) >> 4) - 1
    print('enc dir: {}, {}'.format(enc_dir_left, enc_dir_right))

    # print the statuses
    print('STATUS: [{}, {}, {}]'.format(status[25], status[26], status[27]))

    # human readable power status
    power_status = status[25]
    _power_status = ''
    if power_status & 0x80:
        _power_status += 'CMD_TIMEOUT | '

    if power_status & 0x40:
        _power_status += 'POWER_ALERT | '
    else:
       _power_status += 'POWER_GOOD | '

    if power_status & 0x20:
        _power_status += 'RIGHT AMP LIMIT | '
    if power_status & 0x10:
        _power_status += 'LEFT AMP LIMIT | '
    if power_status & 0x08:
        _power_status += 'MAIN AMP LIMIT | '
    if power_status & 0x04:
        _power_status += 'BAT VOLTS HIGH | '
    if power_status & 0x02:
        _power_status += 'BAT VOLTS LOW | '
    if power_status & 0x01:
        _power_status += 'AUX CTL ON | '

    _power_status_len = len(_power_status)
    if _power_status_len:
        print('POWER_STATUS:', _power_status[0:_power_status_len - 3])

    # human readable motor status
    motor_status = status[26]
    _motor_status = 'MOTOR_STATUS: '

    if motor_status & 0x80:
        _motor_status += 'FLT RIGHT | '
    if motor_status & 0x40:
        _motor_status += 'FLT LEFT | '

    if motor_status & 0x20:
       _motor_status += 'FWD RIGHT | '
    else:
       _motor_status += 'REV RIGHT | '

    if motor_status & 0x10:
       _motor_status += 'FWD LEFT | '
    else:
       _motor_status += 'REV LEFT | '

    if motor_status & 0x04:
       _motor_status += 'MODE1 | '

    if motor_status & 0x08:
       _motor_status += 'MODE2 | '

    drive_mode = (motor_status & 0x01) + (motor_status & 0x02);

    _motor_status += 'DRIVE = '
    _motor_status += str(drive_mode)

    print(_motor_status)

    # human readable system status
    system_status = status[27]
    _system_status = ''

    # TODO: added more status

    if system_status & 0x80:
        _system_status += 'EEPROM_INIT_ERROR | '

    if system_status & 0x40:
        _system_status += 'RESTART_REQUIRED | '

    if system_status & 0x01:
        _system_status += 'EEPROM_WRITE_ERROR | '

    if system_status & 0x20:
        _system_status += 'BAT_CUTOFF | '
    if system_status & 0x10:
        _system_status += 'WATCHDOG_RESET | '
    if system_status & 0x08:
        _system_status += 'LAST_OFF_BAT_CUTOFF | '
    if system_status & 0x04:
        _system_status += 'INA219_FAULT (motors off until a board reset) | '
    if system_status & 0x02:
        _system_status += 'INITIAL_UPDATE_ERROR | '

    _system_status_len = len(_system_status)
    if _system_status_len:
        print('SYSTEM_STATUS:', _system_status[0:_system_status_len - 3])
    else:
        print('SYSTEM_STATUS: OK')

    # byte 24 bit 3, firmware from 2026-12-25: needed for DFU, and the board does not go to sleep meanwhile
    print('USB cable: %s' % ('plugged in' if status[24] & 0x08 else 'no'))

    print('packet seq: %s' % status[28])

    phase_error = (status[29] << 8) | status[30]
    print('phase_error: %s 1/32768' % phase_error)

    packet_checksum = status[31]

    hash = crc8.crc8()
    hash.update(bytearray(status[0:29]))
    calculated_checksum = int(hash.hexdigest(), 16)

    if calculated_checksum != packet_checksum:
      print('packet checksum: %s' % packet_checksum)
      print('calculated checksum: %s' % calculated_checksum)
      print('INVALID CHECKSUM')
    else:
      print('VALID CHECKSUM')

