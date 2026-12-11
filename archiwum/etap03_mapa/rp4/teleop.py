#!/usr/bin/env python3
import curses
import math
import time

import rclpy
from geometry_msgs.msg import Twist

WHEELBASE = 0.1474
DELTA_MAX = math.atan(WHEELBASE / 0.32)
V_STEP = 0.03
V_MAX = 0.45
V_START = 0.30
V_MIN = 0.28
STEER_STEP = 0.25


def omega_for(v, steer):
    return v * math.tan(steer * DELTA_MAX) / WHEELBASE


def run(scr):
    curses.cbreak()
    scr.nodelay(True)
    scr.keypad(True)
    rclpy.init()
    node = rclpy.create_node('teleop_klawiatura')
    pub = node.create_publisher(Twist, '/cmd_vel', 10)
    v = 0.0
    steer = 0.0
    msg = Twist()
    try:
        while True:
            k = scr.getch()
            while k != -1:
                if k in (ord('w'), curses.KEY_UP):
                    if v < 0:
                        v = 0.0 if v + V_STEP > -V_MIN else v + V_STEP
                    elif v == 0:
                        v = V_START
                    else:
                        v = min(V_MAX, v + V_STEP)
                elif k in (ord('s'), curses.KEY_DOWN):
                    if v > 0:
                        v = 0.0 if v - V_STEP < V_MIN else v - V_STEP
                    elif v == 0:
                        v = -V_START
                    else:
                        v = max(-V_MAX, v - V_STEP)
                elif k in (ord('a'), curses.KEY_LEFT):
                    steer = min(1.0, steer + STEER_STEP)
                elif k in (ord('d'), curses.KEY_RIGHT):
                    steer = max(-1.0, steer - STEER_STEP)
                elif k == ord('e'):
                    steer = 0.0
                elif k == ord(' '):
                    v, steer = 0.0, 0.0
                elif k == ord('q'):
                    return
                k = scr.getch()
            msg.linear.x = v
            msg.angular.z = omega_for(v, steer) if v != 0 else 0.0
            pub.publish(msg)
            scr.erase()
            scr.addstr(0, 0, 'W/S lub strzalki gora/dol: jazda przod/tyl (kolejne nacisniecia = szybciej/wolniej)')
            scr.addstr(1, 0, 'A/D lub strzalki lewo/prawo: skret o 1/4   E: kola prosto')
            scr.addstr(2, 0, 'SPACJA: STOP   Q: wyjscie (auto staje)')
            scr.addstr(4, 0, 'predkosc %+.2f m/s   skret %+.2f' % (v, steer))
            scr.refresh()
            time.sleep(0.05)
    finally:
        msg.linear.x = msg.angular.z = 0.0
        for _ in range(5):
            pub.publish(msg)
            time.sleep(0.02)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    curses.wrapper(run)
