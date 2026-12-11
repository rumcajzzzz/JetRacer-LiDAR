#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import argparse
import math
import socket
import struct
import time

PORT = 5005
FMT = '!Iff'
WHEELBASE = 0.1474
R_MIN = 0.32
DELTA_MAX = math.atan(WHEELBASE / R_MIN)
V_EPS = 0.02
WATCHDOG_S = 0.3

STEERING_GAIN = -0.9
STEERING_OFFSET = -0.06
STEER_SIGN = 1.0
THROTTLE_GAIN = 1.0
THR_SIGN = -1.0
K_V = 1.0
THR_MIN = 0.28
THR_MIN_TURN = 0.46
THR_MAX = 0.50


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def convert(v, omega, k_v=K_V, thr_min=THR_MIN, thr_max=THR_MAX,
            steer_sign=STEER_SIGN):
    if not (math.isfinite(v) and math.isfinite(omega)) or abs(v) < V_EPS:
        return 0.0, 0.0
    delta = math.atan(WHEELBASE * omega / v)
    steering = clamp(steer_sign * delta / DELTA_MAX, -1.0, 1.0)
    floor = thr_min + (THR_MIN_TURN - thr_min) * abs(steering)
    thr = math.copysign(max(floor, k_v * abs(v)), v)
    return steering, clamp(thr, -thr_max, thr_max)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--dry', action='store_true')
    ap.add_argument('--port', type=int, default=PORT)
    args = ap.parse_args()

    car = None
    if not args.dry:
        from jetracer.nvidia_racecar import NvidiaRacecar
        car = NvidiaRacecar()
        car.steering_gain = STEERING_GAIN
        car.steering_offset = STEERING_OFFSET
        car.throttle_gain = THROTTLE_GAIN
        car.steering = 0.0
        car.throttle = 0.0

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(('0.0.0.0', args.port))
    sock.settimeout(0.05)
    print('Słucham UDP :%d  dry=%s  delta_max=%.1f deg'
          % (args.port, args.dry, math.degrees(DELTA_MAX)))

    last_rx = 0.0
    stopped = True
    last_seq = None
    n = 0
    try:
        while True:
            now = time.monotonic()
            try:
                data, addr = sock.recvfrom(64)
            except socket.timeout:
                data = None
            if data and len(data) == struct.calcsize(FMT):
                seq, v, omega = struct.unpack(FMT, data)
                if now - last_rx > 1.0:
                    last_seq = None
                if last_seq is not None and seq <= last_seq and last_seq - seq < 1000:
                    continue
                last_seq = seq
                last_rx = now
                steering, throttle = convert(v, omega)
                if car:
                    car.steering = steering
                    car.throttle = THR_SIGN * throttle
                stopped = False
                n += 1
                if n % 20 == 0:
                    print('seq=%d v=%.2f w=%.2f -> steer=%.2f thr=%.2f'
                          % (seq, v, omega, steering, throttle))
            if not stopped and now - last_rx > WATCHDOG_S:
                if car:
                    car.throttle = 0.0
                    car.steering = 0.0
                stopped = True
                print('WATCHDOG: brak komend > %.1f s -> STOP' % WATCHDOG_S)
    except KeyboardInterrupt:
        pass
    finally:
        if car:
            car.throttle = 0.0
            car.steering = 0.0
        print('Koniec, silnik zatrzymany.')


if __name__ == '__main__':
    main()
