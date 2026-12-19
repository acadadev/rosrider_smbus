#!/usr/bin/env python3
'''
Copyright (c) 2026 Acada Robotics and Can Altineller

profiler_motor.py: open-loop motor profile of a ROSRider board, both wheels, both directions,
and a fit of the DC motor model for each wheel and direction:

    V_app = R * I + KT * omega_motor + V0

    V_app        bus voltage * |PWM| / PWM_SCALE, the average voltage the driver applies
    I            motor current from the board's own current sense (status cs, amps), as the firmware reads it
    omega_motor  wheel speed * GEAR_RATIO, rad/s: KT is per motor rad/s, as the yaml's LEFT_KT/RIGHT_KT
    V0           a constant drop (driver, brushes); the board's feed-forward has no term for it

R is fixed to the measured winding resistance (--r, default per robot), so the fit gives KT and V0.
It also fits the plain speed line V_app = a * omega_wheel + b, which needs no current at all: it is the
open-loop voltage (and PWM) a wheel needs to hold a speed on the stand, what the feed-forward has to give.

The INA219 bus current is logged but not used as motor current: bus current / duty is not the motor
current, because the motor current keeps flowing (and at speed reverses) while the PWM is off without
passing through the INA219. Fitted as motor current it gave KT 0.013 with V0 -2.5 V on 2026-12-18.
A free fit of R, KT and V0 is printed as a check. One fit over all steps of a direction, instead of one
KT per step, keeps V0 out of KT: a per-step KT that falls with speed is V0 / omega, not a real effect.
The steps where the wheel does not turn give the breakaway PWM.

Wheels must be off the ground. Run it on the robot, with rosrider_node stopped (it sends its own
commands and rewrites the parameters):

    sudo systemctl stop rosrider_upstart
    python3 profiler_motor.py --robot duckiebot
    sudo systemctl start rosrider_upstart

The board accepts open-loop PWM only in DRIVE_MODE 1 (PWM), which it refuses while CASCADED is on.
The profiler sets CASCADED off and DRIVE_MODE 1 and resets the board so it starts in that mode, and at the end (also on Ctrl-C or an error) sets
PWM 0, DRIVE_MODE back (--restore-mode, default 3) and CASCADED back on (unless --no-cascaded), and
resets the board (sysctl 0x01) so it boots clean. These writes go to the board's EEPROM; the node
rewrites all parameters from the yaml when it starts.

Each wheel is swept alone (the other at PWM 0), forward then reverse; before each sweep it logs the
idle bus current at PWM 0.

Output: <out>_samples.csv (every status read) and <out>_steps.csv (the mean of each step), and the
fit on the console.
'''

import argparse
import math
import struct
import sys
import time

import crc8
from smbus2 import SMBus

DEVICE_ADDR = 0x3C
BUS_NUM = 1

ROBOTS = {
    # gear ratio, encoder ppr, winding resistance in ohm (measured)
    'duckiebot': (45.0, 12, 28.0),      # 28 ohm measured on the coil, 2026-12-18
    'caretta': (65.0, 48, 2.0),
}

MOTOR_COMMAND = 0x01
STATUS_REGISTER = 0xA0
RESULT_REGISTER = 0xB0
EEPROM_WRITE_UINT8 = 0x0A
EEPROM_WRITE_BOOL = 0x0E
SYSCTL_COMMAND = 0x04
SYSCTL_CODE_RESET = 0x01
PARAM_DRIVE_MODE = 3                    # uint8
PARAM_CASCADED = 1                      # bool (index 1 since firmware version 0x02)
MODE_PWM = 1

CS_SCALE = 6.6 / 32767.0                # status cs to amps
BUS_CURRENT_DIVIDER = 10000.0
BUS_VOLTAGE_DIVIDER = 1000.0


def crc(data):
    h = crc8.crc8()
    h.update(bytes(data))
    return int(h.hexdigest(), 16)


def write_param(bus, register, index, value):
    '''Write one uint8 or bool parameter; returns the board's result code (0 success, 0x80 reboot).'''
    packet = bytearray([index, 0, 0]) + struct.pack('<I', value)
    packet.append(crc(packet))
    bus.write_i2c_block_data(DEVICE_ADDR, register, list(packet))
    time.sleep(0.05)
    result = bus.read_i2c_block_data(DEVICE_ADDR, RESULT_REGISTER, 4)
    if result[0] != register or result[2] != packet[-1]:
        raise IOError(f'parameter write not confirmed: {result}')
    return result[3]


def send_sysctl(bus, code):
    bus.write_i2c_block_data(DEVICE_ADDR, SYSCTL_COMMAND, [0, 0, 0, code])


def send_pwm(bus, left, right):
    '''Signed PWM per wheel: bit 15 of each big-endian word is the direction.'''
    data = []
    for v in (left, right):
        word = list(struct.pack('>h', abs(int(v))))
        if v < 0:
            word[0] |= 0x80
        data += word
    bus.write_i2c_block_data(DEVICE_ADDR, MOTOR_COMMAND, data)


def read_status(bus, rpm_factor):
    s = bus.read_i2c_block_data(DEVICE_ADDR, STATUS_REGISTER, 32)
    if crc(s[0:29]) != s[31]:
        return None
    enc_dir_l = (s[24] & 0x0F) - 1
    enc_dir_r = ((s[24] & 0xF0) >> 4) - 1
    return {
        'bus_i': (s[8] << 8 | s[9]) / BUS_CURRENT_DIVIDER,
        'bus_v': (s[10] << 8 | s[11]) / BUS_VOLTAGE_DIVIDER,
        'cs_l': int.from_bytes(bytes(s[12:14]), 'big', signed=True) * CS_SCALE,
        'cs_r': int.from_bytes(bytes(s[14:16]), 'big', signed=True) * CS_SCALE,
        'pwm_l': int.from_bytes(bytes(s[16:18]), 'big', signed=True),
        'pwm_r': int.from_bytes(bytes(s[18:20]), 'big', signed=True),
        'rpm_l': (s[20] << 8 | s[21]) * rpm_factor * enc_dir_l,
        'rpm_r': (s[22] << 8 | s[23]) * rpm_factor * enc_dir_r,
        'pwr': s[25], 'motor': s[26],
    }


def lstsq(rows, ys):
    '''Least squares without numpy: solve the normal equations by Gauss-Jordan.'''
    n = len(rows[0])
    a = [[sum(r[i] * r[j] for r in rows) for j in range(n)] + [sum(r[i] * y for r, y in zip(rows, ys))]
         for i in range(n)]
    for c in range(n):
        p = max(range(c, n), key=lambda k: abs(a[k][c]))
        a[c], a[p] = a[p], a[c]
        if abs(a[c][c]) < 1e-12:
            return None
        for k in range(n):
            if k != c:
                f = a[k][c] / a[c][c]
                a[k] = [x - f * y for x, y in zip(a[k], a[c])]
    return [a[i][n] / a[i][i] for i in range(n)]


def fit(steps, r_fixed, min_omega):
    '''steps: (v_app, i, omega_motor) per step. Returns fixed-R and free fits and the rms error in volts.'''
    turning = [s for s in steps if s[2] > min_omega]
    out = {'n': len(turning)}
    if len(turning) >= 2:
        kt_v0 = lstsq([(w, 1.0) for _, _, w in turning], [v - r_fixed * i for v, i, _ in turning])
        if kt_v0:
            kt, v0 = kt_v0
            res = [v - (r_fixed * i + kt * w + v0) for v, i, w in turning]
            out['fixed'] = (r_fixed, kt, v0, math.sqrt(sum(x * x for x in res) / len(res)))
    if len(turning) >= 4:
        free = lstsq([(i, w, 1.0) for _, i, w in turning], [v for v, _, _ in turning])
        if free:
            res = [v - (free[0] * i + free[1] * w + free[2]) for v, i, w in turning]
            out['free'] = (free[0], free[1], free[2], math.sqrt(sum(x * x for x in res) / len(res)))
    return out


def wait_board(bus, rpm_factor, timeout=10.0):
    t = time.time()
    while time.time() - t < timeout:
        try:
            if read_status(bus, rpm_factor):
                return True
        except IOError:
            pass
        time.sleep(0.2)
    return False


def hold(bus, args, rpm_factor, cmd_l, cmd_r, seconds, log, tag, t0, keep_from=0.0):
    '''Send the command at args.rate for seconds; returns the status reads after keep_from seconds.'''
    period = 1.0 / args.rate
    acc = []
    t_start = time.time()
    for k in range(int(seconds * args.rate)):
        send_pwm(bus, cmd_l, cmd_r)
        time.sleep(0.005)
        try:
            st = read_status(bus, rpm_factor)
        except IOError:
            st = None
        if st:
            keep = k >= keep_from * args.rate
            log.write(f"{time.time() - t0:.3f},{tag},{cmd_l},{cmd_r},{int(keep)},{st['bus_v']:.3f},{st['bus_i']:.4f},"
                      f"{st['cs_l']:.4f},{st['cs_r']:.4f},{st['pwm_l']},{st['pwm_r']},"
                      f"{st['rpm_l']:.3f},{st['rpm_r']:.3f},{st['pwr']},{st['motor']}\n")
            if keep:
                acc.append(st)
        wait = t_start + (k + 1) * period - time.time()
        if wait > 0:
            time.sleep(wait)
    return acc


def mean(acc, key):
    return sum(a[key] for a in acc) / len(acc)


def main():
    ap = argparse.ArgumentParser(description='Open-loop motor profile and DC motor fit (see the docstring).')
    ap.add_argument('--robot', choices=ROBOTS, default='duckiebot')
    ap.add_argument('--r', type=float, help='winding resistance in ohm (default: the robot\'s measured value)')
    ap.add_argument('--pwm-step', type=int, default=16)
    ap.add_argument('--pwm-max', type=int, default=224)
    ap.add_argument('--pwm-scale', type=float, default=256.0)
    ap.add_argument('--settle', type=float, default=2.0, help='seconds at each step before measuring')
    ap.add_argument('--measure', type=float, default=2.0, help='seconds of measurement at each step')
    ap.add_argument('--idle', type=float, default=2.0, help='seconds of idle bus current before each sweep')
    ap.add_argument('--rate', type=float, default=20.0, help='command and status rate, Hz')
    ap.add_argument('--fw-rate', type=float, default=20.0, help='the board\'s UPDATE_RATE, Hz')
    ap.add_argument('--wheels', choices=('both', 'left', 'right'), default='both')
    ap.add_argument('--dirs', choices=('both', 'fwd', 'rev'), default='both')
    ap.add_argument('--restore-mode', type=int, default=3, help='DRIVE_MODE to set at the end')
    ap.add_argument('--no-cascaded', action='store_true', help='leave CASCADED off at the end')
    ap.add_argument('--out', default='motor_profile')
    args = ap.parse_args()

    gear, ppr, r_meas = ROBOTS[args.robot]
    r_fixed = args.r if args.r is not None else r_meas
    rpm_factor = 60.0 * args.fw_rate / (ppr * gear)
    to_omega = gear * 2 * math.pi / 60.0                       # wheel rpm to motor rad/s
    min_omega = 2.0 * to_omega                                 # turning: above 2 wheel rpm
    wheels = {'both': ('left', 'right'), 'left': ('left',), 'right': ('right',)}[args.wheels]
    dirs = {'both': (1, -1), 'fwd': (1,), 'rev': (-1,)}[args.dirs]
    pwms = list(range(args.pwm_step, args.pwm_max + 1, args.pwm_step))

    log = open(f'{args.out}_samples.csv', 'w')
    log.write('t,tag,cmd_l,cmd_r,kept,bus_v,bus_i,cs_l,cs_r,pwm_l,pwm_r,rpm_l,rpm_r,pwr,motor\n')
    steps = []                                                 # (wheel, dir, pwm, v_app, i_ina, i_cs, omega, bus_v, bus_i, idle)
    t0 = time.time()

    with SMBus(BUS_NUM) as bus:
        try:
            print(f'{args.robot}: gear {gear}, ppr {ppr}, R {r_fixed} ohm; PWM {pwms[0]}..{pwms[-1]} step {args.pwm_step}, '
                  f'{args.settle:.1f}+{args.measure:.1f} s per step, wheels {wheels}', file=sys.stderr)
            send_pwm(bus, 0, 0)
            print(f'CASCADED off: result {write_param(bus, EEPROM_WRITE_BOOL, PARAM_CASCADED, 0)}', file=sys.stderr)
            res = write_param(bus, EEPROM_WRITE_UINT8, PARAM_DRIVE_MODE, MODE_PWM)
            if res not in (0, 0x10):
                raise RuntimeError(f'DRIVE_MODE {MODE_PWM} refused: result {res}')
            send_sysctl(bus, SYSCTL_CODE_RESET)
            time.sleep(2.0)
            if not wait_board(bus, rpm_factor):
                raise RuntimeError('board did not come back after the reset')
            print('board reset into PWM mode', file=sys.stderr)

            for wheel in wheels:
                for d in dirs:
                    idle_acc = hold(bus, args, rpm_factor, 0, 0, args.idle, log, f'{wheel}_idle', t0, keep_from=args.idle / 2)
                    idle = mean(idle_acc, 'bus_i') if idle_acc else 0.0
                    print(f'{wheel} {"fwd" if d > 0 else "rev"}: idle bus current {idle * 1000:.1f} mA', file=sys.stderr)
                    for pwm in pwms:
                        cmd = d * pwm
                        cl, cr = (cmd, 0) if wheel == 'left' else (0, cmd)
                        acc = hold(bus, args, rpm_factor, cl, cr, args.settle + args.measure, log,
                                   f'{wheel}_{d:+d}_{pwm}', t0, keep_from=args.settle)
                        if not acc:
                            print(f'  PWM {pwm}: no valid status', file=sys.stderr)
                            continue
                        k = 'l' if wheel == 'left' else 'r'
                        bus_v, bus_i = mean(acc, 'bus_v'), mean(acc, 'bus_i')
                        duty = pwm / args.pwm_scale
                        v_app = bus_v * duty
                        i_ina = max(0.0, bus_i - idle) / duty
                        i_cs = abs(mean(acc, 'cs_' + k))
                        omega = abs(mean(acc, 'rpm_' + k)) * to_omega
                        steps.append((wheel, d, pwm, v_app, i_ina, i_cs, omega, bus_v, bus_i, idle))
                        print(f'  PWM {cmd:+4d}: {v_app:5.2f} V  {omega / gear:6.2f} wheel rad/s  '
                              f'I ina {i_ina:.3f} A  cs {i_cs:.3f} A  pwr {acc[-1]["pwr"]}', file=sys.stderr)
                    hold(bus, args, rpm_factor, 0, 0, 1.0, log, f'{wheel}_stop', t0)
        finally:
            for _ in range(5):
                try:
                    send_pwm(bus, 0, 0)
                except IOError:
                    pass
                time.sleep(0.05)
            try:
                print(f'DRIVE_MODE {args.restore_mode}: result '
                      f'{write_param(bus, EEPROM_WRITE_UINT8, PARAM_DRIVE_MODE, args.restore_mode)}', file=sys.stderr)
                if not args.no_cascaded:
                    print(f'CASCADED on: result {write_param(bus, EEPROM_WRITE_BOOL, PARAM_CASCADED, 1)}', file=sys.stderr)
                send_sysctl(bus, SYSCTL_CODE_RESET)
                print('board reset; start rosrider_upstart again', file=sys.stderr)
            except IOError as e:
                print(f'restore failed ({e}): set DRIVE_MODE and CASCADED by hand', file=sys.stderr)
            log.close()

    with open(f'{args.out}_steps.csv', 'w') as f:
        f.write('wheel,dir,pwm,v_app,i_ina,i_cs,omega_motor,bus_v,bus_i,idle_bus_i\n')
        for row in steps:
            f.write(','.join(str(x) if isinstance(x, (str, int)) else f'{x:.5f}' for x in row) + '\n')
    report(steps, r_fixed, min_omega, gear)
    print(f'\nsamples: {args.out}_samples.csv, steps: {args.out}_steps.csv')


def report(steps, r_fixed, min_omega, gear, bus_v=None):
    print(f'\nV_app = a * omega_wheel + b (turning steps), and V_app = R*I_cs + KT*omega_motor + V0 with R {r_fixed} ohm')
    for wheel in ('left', 'right'):
        for d in (1, -1):
            rows = [s for s in steps if s[0] == wheel and s[1] == d]
            if not rows:
                continue
            moving = [s for s in rows if s[6] > min_omega]
            v_bus = sum(s[7] for s in rows) / len(rows)
            print(f'{wheel} {"fwd" if d > 0 else "rev"}: breakaway at PWM {min(s[2] for s in moving) if moving else None}')
            if len(moving) >= 2:
                a, b = lstsq([(s[6] / gear, 1.0) for s in moving], [s[3] for s in moving])
                res = [s[3] - (a * s[6] / gear + b) for s in moving]
                rms = math.sqrt(sum(x * x for x in res) / len(res))
                k = 256.0 / v_bus
                print(f'  speed line: a {a:.4f} V per wheel rad/s ({a / gear:.5f} per motor rad/s), b {b:.3f} V, '
                      f'rms {rms * 1000:.0f} mV; at {v_bus:.2f} V: PWM = {a * k:.2f} * omega_wheel + {b * k:.1f}')
            fr = fit([(s[3], s[5], s[6]) for s in rows], r_fixed, min_omega)
            if 'fixed' in fr:
                _, kt, v0, rms = fr['fixed']
                print(f'  with I_cs: KT {kt:.5f} V per motor rad/s, V0 {v0:.3f} V, rms {rms * 1000:.0f} mV')


if __name__ == '__main__':
    main()
