#!/usr/bin/env python3
import argparse
import json
import math
import os
import signal
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import FollowPath
from nav_msgs.msg import Path
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan

import przeszkody as P
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

STEP = 0.02
TAU_S = 0.3
TURN_RATE = 99.0
RATE_M = 0.15
RATE_RAD = math.radians(5.0)
POSTOJ_S = 2.5
POSTOJ_M = 0.03
KAMERA_S = 0.09


def stadium(cx, cy, th, r, l):
    pts = []
    per = 2 * l + 2 * math.pi * r
    n = int(per / STEP)
    c, s = math.cos(th), math.sin(th)
    for i in range(n):
        d = per * i / n
        if d < l:
            x, y, yaw = -l / 2 + d, -r, 0.0
        elif d < l + math.pi * r:
            a = -math.pi / 2 + (d - l) / r
            x, y, yaw = l / 2 + r * math.cos(a), r * math.sin(a), a + math.pi / 2
        elif d < 2 * l + math.pi * r:
            x, y, yaw = l / 2 - (d - l - math.pi * r), r, math.pi
        else:
            a = math.pi / 2 + (d - 2 * l - math.pi * r) / r
            x, y, yaw = -l / 2 + r * math.cos(a), r * math.sin(a), a + math.pi / 2
        pts.append((cx + x * c - y * s, cy + x * s + y * c, yaw + th))
    return pts


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def bezier(p0, yaw0, p3, yaw3):
    d = math.hypot(p3[0] - p0[0], p3[1] - p0[1])
    k = d / 3
    p1 = (p0[0] + k * math.cos(yaw0), p0[1] + k * math.sin(yaw0))
    p2 = (p3[0] - k * math.cos(yaw3), p3[1] - k * math.sin(yaw3))
    m = max(2, int(d / STEP))
    out = []
    for i in range(m):
        t = i / m
        u = 1 - t
        x = u ** 3 * p0[0] + 3 * u * u * t * p1[0] + 3 * u * t * t * p2[0] + t ** 3 * p3[0]
        y = u ** 3 * p0[1] + 3 * u * u * t * p1[1] + 3 * u * t * t * p2[1] + t ** 3 * p3[1]
        dx = 3 * u * u * (p1[0] - p0[0]) + 6 * u * t * (p2[0] - p1[0]) + 3 * t * t * (p3[0] - p2[0])
        dy = 3 * u * u * (p1[1] - p0[1]) + 6 * u * t * (p2[1] - p1[1]) + 3 * t * t * (p3[1] - p2[1])
        out.append((x, y, math.atan2(dy, dx)))
    return out


def find_entry(pts, p, max_dist=2.0):
    best = None
    c, s = math.cos(p[2]), math.sin(p[2])
    for d in (1, -1):
        for i, (x, y, yaw) in enumerate(pts):
            ty = yaw if d > 0 else yaw + math.pi
            if abs(wrap(ty - p[2])) > math.radians(12):
                continue
            dx, dy = x - p[0], y - p[1]
            fwd = dx * c + dy * s
            dist = math.hypot(dx, dy)
            if fwd < 0.5 or dist > max_dist:
                continue
            score = dist + 2 * abs(-dx * s + dy * c)
            if best is None or score < best[0]:
                best = (score, i, d)
    return best


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--okrazenia', type=float, default=3.0)
    ap.add_argument('--okno', type=float, default=1.8)
    ap.add_argument('--owal', default=os.path.expanduser('~/kalib/owal.json'))
    ap.add_argument('--przeszkody', type=int, default=1)
    ap.add_argument('--pas', type=float, default=0.25)
    ap.add_argument('--mapa', default=os.path.expanduser('~/mapy/pokoj_2026-12-11.yaml'))
    ap.add_argument('--brama', type=int, default=1)
    ap.add_argument('--kamera', type=int, default=1)
    args = ap.parse_args()
    o = json.load(open(args.owal))
    pts = stadium(o['CX'], o['CY'], math.radians(o['ANGLE_DEG']), o['R'], o['L'])
    n = len(pts)
    win = int(args.okno / STEP)

    for s in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(s, signal.default_int_handler)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('owal_jazda')
    buf = Buffer()
    TransformListener(buf, node)
    client = ActionClient(node, FollowPath, 'follow_path')
    stop_pub = node.create_publisher(Twist, '/cmd_vel', 10)
    mapa = P.read_map(args.mapa)
    profil = P.room_profile(mapa, pts) if args.przeszkody else None
    pole = P.wall_field(mapa) if args.przeszkody else None
    skan = {'msg': None, 'poz': None}
    node.create_subscription(LaserScan, '/scan', lambda m: skan.update(msg=m, poz=m), qos_profile_sensor_data)
    kam = {'msg': None, 't': 0.0}
    if args.przeszkody and args.kamera:
        def on_kam(m):
            kam['msg'], kam['t'] = m, time.monotonic()
        node.create_subscription(LaserScan, '/camera_scan', on_kam, qos_profile_sensor_data)

    def lookup(target, source, when=None):
        try:
            t = buf.lookup_transform(target, source, when or Time(), Duration(seconds=0.0 if when else 0.2))
        except Exception:
            return None
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return t.transform.translation.x, t.transform.translation.y, yaw

    def to_map(po, om):
        dx, dy = po[0] - om[0], po[1] - om[1]
        c, s = math.cos(om[2]), math.sin(om[2])
        return c * dx + s * dy, -s * dx + c * dy, wrap(po[2] - om[2])

    flt = {'om': None, 't': 0.0, 'skok': 0.0, 'yaw': None, 'ty': 0.0, 'w': 0.0}

    def update_om(now, po):
        if po is not None:
            if flt['yaw'] is not None and now - flt['ty'] > 0.05:
                flt['w'] = abs(wrap(po[2] - flt['yaw'])) / (now - flt['ty'])
            if flt['yaw'] is None or now - flt['ty'] > 0.05:
                flt['yaw'], flt['ty'] = po[2], now
        raw = lookup('odom_frame', 'map')
        if raw is None:
            return
        om = flt['om']
        if om is None:
            flt['om'], flt['t'] = raw, now
            return
        dt = max(0.0, now - flt['t'])
        flt['t'] = now
        if flt['w'] > TURN_RATE:
            return
        ddx, ddy, dth = raw[0] - om[0], raw[1] - om[1], wrap(raw[2] - om[2])
        flt['skok'] = math.hypot(ddx, ddy)
        a = 1.0 - math.exp(-dt / TAU_S)
        sx, sy, sth = a * ddx, a * ddy, a * dth
        lim = RATE_M * dt
        n = math.hypot(sx, sy)
        if n > lim:
            sx, sy = sx * lim / n, sy * lim / n
        lim = RATE_RAD * dt
        sth = max(-lim, min(lim, sth))
        flt['om'] = (om[0] + sx, om[1] + sy, wrap(om[2] + sth))

    def pose():
        po = lookup('odom_frame', 'base_link')
        update_om(time.monotonic(), po)
        if po is None or flt['om'] is None:
            return None
        return to_map(po, flt['om'])

    def pose_at(stamp, shift):
        po = lookup('odom_frame', 'base_link', Time.from_msg(stamp) + Duration(seconds=shift))
        return None if po is None else to_map(po, flt['om'])

    t0 = time.monotonic()
    p = None
    while p is None and time.monotonic() - t0 < 30:
        rclpy.spin_once(node, timeout_sec=0.1)
        p = pose()
    if p is None:
        print('brak TF map -> base_link')
        return
    so = o.get('start_olka')
    if args.brama and so:
        dpos = math.hypot(p[0] - so['x'], p[1] - so['y'])
        dyaw = abs(math.degrees(wrap(p[2] - math.radians(so['yaw_deg']))))
        print('brama: %.1f cm i %.1f st od miejsca Olka' % (dpos * 100, dyaw), flush=True)
        if dpos > 0.05 or dyaw > 5:
            print('ODMOWA STARTU: lokalizacja nie zgadza sie z miejscem Olka (restart AMCL / ustaw auto)')
            return
    if not client.wait_for_server(timeout_sec=10):
        print('brak serwera follow_path (controller_server)')
        return

    idx = min(range(n), key=lambda i: (pts[i][0] - p[0]) ** 2 + (pts[i][1] - p[1]) ** 2)
    direction = 1 if abs(wrap(p[2] - pts[idx][2])) < math.pi / 2 else -1
    cte0 = math.hypot(pts[idx][0] - p[0], pts[idx][1] - p[1])
    print('start: indeks %d/%d, kierunek %+d, odleglosc od owalu %.2f m' % (idx, n, direction, cte0))
    approach = []
    if cte0 > 0.10:
        e = find_entry(pts, p)
        if e is None:
            print('brak dojazdu do owalu (auto za daleko albo zle skierowane)')
            return
        _, idx, direction = e
        ty = pts[idx][2] if direction > 0 else pts[idx][2] + math.pi
        approach = bezier(p, p[2], pts[idx], ty)
        print('dojazd: %.2f m do indeksu %d, kierunek %+d' % (len(approach) * STEP, idx, direction))

    os.makedirs(os.path.expanduser('~/logi'), exist_ok=True)
    logf = open(os.path.expanduser('~/logi/okrazenia_%s.csv' % time.strftime('%Y%m%d_%H%M%S')), 'w')
    logf.write('t,x,y,yaw,cte,okrazenie,skok\n')

    lz = None
    t1 = time.monotonic()
    while lz is None and time.monotonic() - t1 < 5:
        rclpy.spin_once(node, timeout_sec=0.1)
        lz = lookup('base_link', 'laser')
    if lz is None:
        print('brak TF base_link -> laser')
        return
    lk = None
    if args.przeszkody and args.kamera:
        t1 = time.monotonic()
        while lk is None and time.monotonic() - t1 < 3:
            rclpy.spin_once(node, timeout_sec=0.1)
            lk = lookup('base_link', 't265_skan')
        kf = kam['msg'] is not None and time.monotonic() - kam['t'] < 1.0
        print('kamera: %s' % ('skan %s' % ('OK' if kf else 'BRAK DANYCH') if lk else 'brak TF t265_skan, tylko LiDAR'), flush=True)
    n_kam = 0
    surowe = []
    k_prev = []
    widziane = {}
    obstacles = []
    ob_log = []
    live_path = os.path.expanduser('~/logi/live.json')
    last_live = 0.0
    route = []
    a_i = 0
    extra = ((0 - idx) * direction) % n
    progress = 0
    laps_done = 0
    last_send = 0.0
    last_print = 0.0
    gh_future = None
    cte_lap = []
    zle = []
    zgoda = []
    postoj = None
    t_lap = time.monotonic()
    try:
        target = int(args.okrazenia * n) + extra
        end, block = target, None
        stop_ob, stopped, t_seen = None, False, 0.0
        while progress < end:
            rclpy.spin_once(node, timeout_sec=0.02)
            p = pose()
            if p is None:
                continue
            if approach:
                ba, bda = a_i, 1e9
                for k in range(a_i, min(len(approach), a_i + 40)):
                    d = (approach[k][0] - p[0]) ** 2 + (approach[k][1] - p[1]) ** 2
                    if d < bda:
                        ba, bda = k, d
                a_i = ba
                d_oval = math.hypot(pts[idx][0] - p[0], pts[idx][1] - p[1])
                if a_i >= len(approach) - 5 or d_oval < 0.08:
                    print('dojazd zakonczony, start okrazen', flush=True)
                    approach = []
                    t_lap = time.monotonic()
            best, bd = idx, 1e9
            for k in range(-20, 60):
                j = (idx + direction * k) % n
                d = (pts[j][0] - p[0]) ** 2 + (pts[j][1] - p[1]) ** 2
                if d < bd:
                    best, bd = j, d
            step = ((best - idx) * direction) % n
            if approach:
                step = 0
                bd = bda
            if step < n // 2:
                progress += step
                idx = best
            cte = math.sqrt(bd)
            avoid = [ob for ob in obstacles if ob is not block and not ob[5]]
            if cte > 0.30 + (abs(P.offset_at(progress, avoid)) if avoid else 0.0):
                print('STOP: odchylka %.0f cm > 30 cm (skok lokalizacji?)' % (cte * 100), flush=True)
                break
            sm = skan['poz']
            if sm is not None:
                skan['poz'] = None
                ps = pose_at(sm.header.stamp, sm.scan_time / 2) or p
                c2, s2 = math.cos(ps[2]), math.sin(ps[2])
                zg = P.agreement(P.scan_points(sm.ranges, sm.angle_min, sm.angle_increment, 0.6,
                                               ps[0] + c2 * lz[0] - s2 * lz[1], ps[1] + s2 * lz[0] + c2 * lz[1],
                                               ps[2] + lz[2], 4.0), mapa)
                if zg is not None:
                    zgoda.append(zg)
                    zle = zle + [zg] if zg < P.AGREE_MIN and not stopped else []
                if len(zle) >= P.AGREE_SCANS:
                    print('STOP: pozycja nie zgadza sie z LiDAR-em (zgodnosc z mapa %.0f%%), ustaw auto u Olka'
                          % (100 * zle[-1]), flush=True)
                    break
            lap = max(0.0, progress - extra) / n
            if args.przeszkody and not approach and skan['msg'] is not None:
                sm = skan['msg']
                skan['msg'] = None
                ps = pose_at(sm.header.stamp, sm.scan_time / 2) or p
                c2, s2 = math.cos(ps[2]), math.sin(ps[2])
                pl = P.scan_points(sm.ranges, sm.angle_min, sm.angle_increment, sm.range_min,
                                   ps[0] + c2 * lz[0] - s2 * lz[1], ps[1] + s2 * lz[0] + c2 * lz[1],
                                   ps[2] + lz[2], 2.2)
                pc = []
                km = kam['msg']
                if lk is not None and km is not None and time.monotonic() - kam['t'] < 0.3:
                    pk = pose_at(km.header.stamp, -KAMERA_S) or p
                    c3, s3 = math.cos(pk[2]), math.sin(pk[2])
                    pc = P.scan_points(km.ranges, km.angle_min, km.angle_increment, km.range_min,
                                       pk[0] + c3 * lk[0] - s3 * lk[1], pk[1] + s3 * lk[0] + c3 * lk[1],
                                       pk[2] + lk[2], km.range_max + 0.01)
                    n_kam += 1
                surowe.append((sm, km if pc else None, p, flt['om'], round(lap, 3)))
                hl = P.hits_of(pl, pts, idx, direction, 100, args.pas - 0.05, mapa, 0)
                hc = P.hits_of(pc, pts, idx, direction, 100, args.pas - 0.05, mapa, 1) if pc else []
                if hl or hc:
                    wl, kor = P.align(pl, (ps[0], ps[1]), mapa, pole)
                    hl = P.hits_of(pl, pts, idx, direction, 100, args.pas - 0.05, mapa, 0, wl)
                    hc = P.hits_of(pc, pts, idx, direction, 100, args.pas - 0.05, mapa, 1,
                                   P.move(pc, (ps[0], ps[1]), kor)) if pc else []
                if stopped and P.blocked(pl, ps, direction):
                    t_seen = time.monotonic()
                k_now = []
                for det, tags in P.merge_all(hl, hc):
                    src = 'lk' if tags == {0, 1} else ('k' if tags == {1} else 'l')
                    if src == 'k':
                        a0 = progress + det[0]
                        k_now.append(a0)
                        if not any(abs(a0 - b0) <= 6 for b0 in k_prev):
                            continue
                    jm = (idx + direction * (det[0] + det[1]) // 2) % n
                    dm = (det[2] + det[3]) / 2
                    ob_log.append((round(pts[jm][0] + dm * math.sin(pts[jm][2]), 3),
                                   round(pts[jm][1] - dm * math.cos(pts[jm][2]), 3), round(lap, 3), src))
                    if P.update(obstacles, det, progress, args.pas,
                                lambda off, a, b, g=P.WALL_GAP: P.fits(profil, idx, direction, off, a, b, g)):
                        ob = obstacles[-1]
                        print('PRZESZKODA %.2f m przed autem, bok %+.2f..%+.2f m [%s] -> wstepnie %s'
                              % (det[0] * STEP, det[2], det[3],
                                 {'l': 'lidar', 'k': 'kamera', 'lk': 'lidar+kamera'}[src],
                                 'STOP (na trajektorii)' if ob[5] else 'objazd %+.2f m' % P.plan_offset(ob)), flush=True)
                    if (stopped and abs(progress + det[0] - stop_ob[0]) < 15
                            and abs(det[2] + det[3]) / 2 <= P.STOP_D + 0.02):
                        t_seen = time.monotonic()
                k_prev = k_now
                obstacles = P.forget(obstacles, widziane)
                obstacles = P.prune(obstacles, progress)
                nb = P.finish(obstacles, target)
                if nb[1] is not None and block is None:
                    print('START ZAJETY PRZEZ PRZESZKODE: zatrzymanie przed nia', flush=True)
                end, block = nb
                if not stopped:
                    stop_ob = P.next_stop(obstacles, progress)
                    if stop_ob is not None and stop_ob[0] - P.STOP_GAP >= end - 6:
                        stop_ob = None
            if stopped:
                postoj = None
                stop_pub.publish(Twist())
                if time.monotonic() - t_seen > 2.0:
                    obstacles = [ob for ob in obstacles if not (ob[5] and abs(ob[0] - stop_ob[0]) < 15)]
                    print('RUSZAM: trajektoria wolna (przeszkoda usunieta albo przesunieta)', flush=True)
                    stopped, stop_ob = False, None
                    last_send = 0.0
                else:
                    continue
            elif stop_ob is not None and progress >= stop_ob[0] - P.STOP_GAP:
                if gh_future is not None and gh_future.done() and gh_future.result() is not None:
                    gh_future.result().cancel_goal_async()
                gh_future = None
                stop_pub.publish(Twist())
                stopped, t_seen = True, time.monotonic()
                print('STOP: przeszkoda na trajektorii (srodek %+.0f cm, %d pomiarow), czekam'
                      % (100 * P.center(stop_ob), len(stop_ob[6])), flush=True)
                continue
            now = time.monotonic()
            if postoj is None or math.hypot(p[0] - postoj[0], p[1] - postoj[1]) > POSTOJ_M:
                postoj = (p[0], p[1], now)
            elif now - postoj[2] > POSTOJ_S:
                print('STOP: auto nie rusza sie od %.1f s mimo gazu (zablokowane?)' % POSTOJ_S, flush=True)
                break
            cte_lap.append(cte)
            logf.write('%.3f,%.4f,%.4f,%.4f,%.4f,%.3f,%.4f\n' % (now - t0, p[0], p[1], p[2], cte, lap, flt['skok']))
            if int(lap) > laps_done:
                laps_done = int(lap)
                print('OKRAZENIE %d: czas %.1f s, odchylka srednia %.1f cm, max %.1f cm'
                      % (int(lap), now - t_lap, 100 * sum(cte_lap) / len(cte_lap), 100 * max(cte_lap)), flush=True)
                cte_lap = []
                t_lap = now
            mo = flt['om'] if now - last_send > 0.5 else None
            if mo is not None:
                ox, oy, oth = mo
                oc, osn = math.cos(oth), math.sin(oth)
                route = list(approach[a_i:])
                for k in range(max(3, min(win, (end if stop_ob is None else min(end, stop_ob[0] - P.STOP_GAP)) + 9 - progress))):
                    j = (idx + direction * k) % n
                    off = P.offset_at(progress + k, avoid) if avoid else 0.0
                    route.append((pts[j][0] + off * math.sin(pts[j][2]), pts[j][1] - off * math.cos(pts[j][2]),
                                  pts[j][2] if direction > 0 else pts[j][2] + math.pi))
                path = Path()
                path.header.frame_id = 'odom_frame'
                for mx, my, myaw in route:
                    ps = PoseStamped()
                    ps.header.frame_id = 'odom_frame'
                    ps.pose.position.x = ox + oc * mx - osn * my
                    ps.pose.position.y = oy + osn * mx + oc * my
                    yaw = oth + myaw
                    ps.pose.orientation.z = math.sin(yaw / 2)
                    ps.pose.orientation.w = math.cos(yaw / 2)
                    path.poses.append(ps)
                goal = FollowPath.Goal()
                goal.path = path
                goal.controller_id = 'FollowPath'
                goal.goal_checker_id = 'goal_checker'
                gh_future = client.send_goal_async(goal)
                last_send = now
            if now - last_live > 0.3 and route:
                last_live = now
                obs_xy = []
                for ob in obstacles:
                    for q in range(int(ob[0]), int(ob[1]) + 1, 2):
                        j = (idx + direction * (q - progress)) % n
                        for dq in (ob[2], ob[3]):
                            obs_xy.append((round(pts[j][0] + dq * math.sin(pts[j][2]), 3),
                                           round(pts[j][1] - dq * math.cos(pts[j][2]), 3)))
                live = {'t': time.time(), 'lap': round(lap, 3), 'cte': round(cte, 3),
                        'route': [(round(r[0], 3), round(r[1], 3)) for r in route[::3]],
                        'obs': obs_xy, 'n_obs': len(obstacles), 'det': ob_log[-30:]}
                with open(live_path + '.tmp', 'w') as lf:
                    json.dump(live, lf)
                os.replace(live_path + '.tmp', live_path)
            if now - last_print > 1.0:
                print('okrazenie %.2f  odchylka %.1f cm' % (lap, cte * 100), flush=True)
                last_print = now
        if cte_lap and laps_done < args.okrazenia:
            print('OKRAZENIE %d: czas %.1f s, odchylka srednia %.1f cm, max %.1f cm, koniec %.0f cm przed startem'
                  % (laps_done + 1, time.monotonic() - t_lap, 100 * sum(cte_lap) / len(cte_lap), 100 * max(cte_lap),
                     (target - progress) * STEP * 100), flush=True)
    except KeyboardInterrupt:
        print('przerwane')
    finally:
        if gh_future is not None and gh_future.done():
            gh = gh_future.result()
            if gh is not None and gh.accepted and gh.status in (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING):
                gh.cancel_goal_async()
        z = Twist()
        for _ in range(10):
            stop_pub.publish(z)
            rclpy.spin_once(node, timeout_sec=0.03)
        logf.close()
        if zgoda:
            print('zgodnosc LiDAR-u z mapa: srednio %.0f%%, najmniej %.0f%%' % (100 * sum(zgoda) / len(zgoda), 100 * min(zgoda)))
        if args.przeszkody and args.kamera:
            ns = {}
            for d in ob_log:
                ns[d[3]] = ns.get(d[3], 0) + 1
            print('kamera uzyta w %d cyklach; wykrycia: lidar %d, kamera %d, oba %d'
                  % (n_kam, ns.get('l', 0), ns.get('k', 0), ns.get('lk', 0)))
        if surowe:
            with open(logf.name.replace('okrazenia_', 'skany_').replace('.csv', '.json'), 'w') as f:
                for a, b, q, om, lap in surowe:
                    f.write(json.dumps([lap, q, om] + [None if m is None else [
                        m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.scan_time, m.angle_min, m.angle_increment,
                        [round(x, 3) if math.isfinite(x) else 0 for x in m.ranges]] for m in (a, b)]) + '\n')
        json.dump(ob_log, open(logf.name.replace('okrazenia_', 'przeszkody_').replace('.csv', '.json'), 'w'))
        node.destroy_node()
        rclpy.try_shutdown()
        print('koniec, auto zatrzymane')


if __name__ == '__main__':
    main()
