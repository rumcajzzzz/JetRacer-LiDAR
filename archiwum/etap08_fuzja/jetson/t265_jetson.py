#!/usr/bin/env python3
import argparse
import math
import os
import socket
import struct
import sys
import threading
import time

sys.path.insert(0, os.path.expanduser("~/jetracer/notebooks/t265_scan"))

import cv2
import numpy as np

import t265_scan as ts

ODOM = struct.Struct("<4sIdB3f4f3f3f")


def parse_args():
    p = argparse.ArgumentParser()
    p.add_argument("--rpi", default="10.0.0.1")
    p.add_argument("--odom-port", type=int, default=5006)
    p.add_argument("--scan-port", type=int, default=5007)
    p.add_argument("--skan", type=int, default=1)
    p.add_argument("--kalibruj", action="store_true")
    p.add_argument("--cam-height", type=float, default=0.0552)
    p.add_argument("--pitch-deg", type=float, default=-1.16)
    p.add_argument("--roll-deg", type=float, default=0.14)
    p.add_argument("--z-min", type=float, default=0.015)
    p.add_argument("--z-max", type=float, default=0.25)
    p.add_argument("--r-min", type=float, default=0.13)
    p.add_argument("--r-max", type=float, default=1.0)
    p.add_argument("--step-deg", type=float, default=0.5)
    p.add_argument("--min-hits", type=int, default=3)
    p.add_argument("--fov-deg", type=float, default=90.0)
    p.add_argument("--width", type=int, default=320)
    p.add_argument("--height", type=int, default=192)
    p.add_argument("--threads", type=int, default=2)
    p.add_argument("--hz", type=float, default=10.0)
    p.add_argument("--skala-glebi", type=float, default=1.17)
    p.add_argument("--skoki", type=int, default=0)
    p.add_argument("--raport", type=float, default=5.0)
    return p.parse_args()


def to_ros(t, r, v, w):
    pos = (-t.z, -t.x, t.y)
    quat = (-r.z, -r.x, r.y, r.w)
    vel = (-v.z, -v.x, v.y)
    ang = (-w.z, -w.x, w.y)
    return pos, quat, vel, ang


class Kamera(object):
    def __init__(self, args):
        self.args = args
        self.rs = ts._import_realsense()
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.odom_addr = (args.rpi, args.odom_port)
        self.scan_addr = (args.rpi, args.scan_port)
        self.lock = threading.Lock()
        self.ready = threading.Event()
        self.pair = None
        self.f1 = {}
        self.f2 = {}
        self.last_pose = -1
        self.n_pose = 0
        self.n_scan = 0
        self.n_pairs = 0
        self.conf = 0
        self.pos = (0.0, 0.0, 0.0)
        self.t_sgbm = 0.0
        self.running = True
        self.seq_scan = 0
        self.geo = None

    def send_pose(self, pf):
        n = pf.get_frame_number()
        if n == self.last_pose:
            return
        self.last_pose = n
        d = pf.get_pose_data()
        pos, quat, vel, ang = to_ros(d.translation, d.rotation, d.velocity, d.angular_velocity)
        pkt = ODOM.pack(b"T2O1", n & 0xFFFFFFFF, pf.get_timestamp(), d.tracker_confidence,
                        *(pos + quat + vel + ang))
        try:
            self.sock.sendto(pkt, self.odom_addr)
        except OSError:
            pass
        self.n_pose += 1
        self.conf = d.tracker_confidence
        self.pos = pos

    def take_fisheye(self, f):
        idx = f.get_profile().stream_index()
        n = f.get_frame_number()
        img = np.asanyarray(f.get_data()).copy()
        mine, other = (self.f1, self.f2) if idx == 1 else (self.f2, self.f1)
        mine.clear()
        mine[n] = img
        if n in other:
            a, b = (img, other[n]) if idx == 1 else (other[n], img)
            other.clear()
            mine.clear()
            with self.lock:
                self.pair = (a, b)
            self.n_pairs += 1
            self.ready.set()

    def handle(self, frame):
        rs = self.rs
        try:
            if frame.is_frameset():
                frames = list(frame.as_frameset())
            else:
                frames = [frame]
            for f in frames:
                st = f.get_profile().stream_type()
                if st == rs.stream.pose:
                    self.send_pose(f.as_pose_frame())
                elif st == rs.stream.fisheye and (self.args.skan or self.args.kalibruj):
                    self.take_fisheye(f)
        except Exception as e:
            print("blad callbacku: %s" % e, flush=True)

    def start(self):
        rs = self.rs
        self.pipe = rs.pipeline()
        cfg = rs.config()
        cfg.enable_stream(rs.stream.pose)
        if self.args.skan or self.args.kalibruj:
            cfg.enable_stream(rs.stream.fisheye, 1)
            cfg.enable_stream(rs.stream.fisheye, 2)
        ps = cfg.resolve(self.pipe).get_device().first_pose_sensor()
        opcje = []
        for nazwa, wartosc in (("enable_pose_jumping", self.args.skoki), ("enable_relocalization", self.args.skoki),
                               ("enable_mapping", 1)):
            opt = getattr(rs.option, nazwa, None)
            if opt is not None and ps.supports(opt):
                ps.set_option(opt, wartosc)
                opcje.append("%s=%d" % (nazwa, ps.get_option(opt)))
        profile = self.pipe.start(cfg, self.handle)
        dev = profile.get_device()
        print("T265 %s fw %s, %s" % (dev.get_info(rs.camera_info.serial_number),
                                     dev.get_info(rs.camera_info.firmware_version), " ".join(opcje)), flush=True)
        if self.args.skan or self.args.kalibruj:
            self.setup_stereo(profile)

    def setup_stereo(self, profile):
        rs = self.rs
        a = self.args
        left = profile.get_stream(rs.stream.fisheye, 1).as_video_stream_profile()
        right = profile.get_stream(rs.stream.fisheye, 2).as_video_stream_profile()
        ex = left.get_extrinsics_to(right)
        R = np.reshape(ex.rotation, (3, 3)).T
        T = np.array(ex.translation)
        k = a.skala_glebi
        self.layout = ts.StereoLayout(baseline=abs(T[0]) * k, valid_width=a.width,
                                      height=a.height, fov_deg=a.fov_deg,
                                      depth_near=0.13 * k)
        L = self.layout
        self.geo = ts.ScanGeometry(L, cam_height=a.cam_height, pitch=math.radians(a.pitch_deg),
                                   roll=math.radians(a.roll_deg), z_min=a.z_min, z_max=a.z_max,
                                   r_min=a.r_min, r_max=a.r_max,
                                   angle_step=math.radians(a.step_deg), min_hits=a.min_hits)
        self.rows = (0, a.height) if a.kalibruj else self.geo.roi
        P1 = np.array([[L.f, 0, L.cx], [0, L.f, L.cy], [0, 0, 1]], dtype=np.float64)
        size = (L.width, L.height)
        self.maps = []
        v0, v1 = self.rows
        for prof, Rr in ((left, np.eye(3)), (right, R)):
            i = prof.get_intrinsics()
            K = np.array([[i.fx, 0, i.ppx], [0, i.fy, i.ppy], [0, 0, 1]], dtype=np.float64)
            D = np.array(i.coeffs[:4], dtype=np.float64)
            mx, my = cv2.fisheye.initUndistortRectifyMap(K, D, Rr, P1, size, cv2.CV_32FC1)
            mx, my = cv2.convertMaps(np.ascontiguousarray(mx[v0:v1]),
                                     np.ascontiguousarray(my[v0:v1]), cv2.CV_16SC2)
            self.maps.append((mx, my))
        self.sgbm = ts.make_sgbm(L)
        print("obraz %dx%d, baza %.4f m, wiersze %d-%d, wiazek %d, kat %.1f..%.1f st"
              % (L.width, L.height, L.baseline, v0, v1, self.geo.n_beams,
                 math.degrees(self.geo.angle_min),
                 math.degrees(self.geo.angle_min + (self.geo.n_beams - 1) * self.geo.angle_increment)),
              flush=True)

    def next_disparity(self, timeout=1.0):
        if not self.ready.wait(timeout):
            return None
        self.ready.clear()
        self.t_start = time.monotonic()
        with self.lock:
            a, b = self.pair
            self.pair = None
        (m1x, m1y), (m2x, m2y) = self.maps
        left = cv2.remap(a, m1x, m1y, cv2.INTER_LINEAR)
        right = cv2.remap(b, m2x, m2y, cv2.INTER_LINEAR)
        raw = self.sgbm.compute(left, right)
        return ts.postprocess_disparity(raw, self.layout.min_disparity, 5)

    def scan_loop(self):
        while self.running:
            disp = self.next_disparity()
            if disp is None:
                continue
            t_min = self.t_start + 1.0 / self.args.hz if self.args.hz > 0 else 0.0
            ranges = self.geo.scan(disp)
            try:
                self.sock.sendto(ts.pack_scan(self.geo, ranges, self.seq_scan), self.scan_addr)
            except OSError:
                pass
            self.seq_scan += 1
            self.n_scan += 1
            self.t_sgbm += time.monotonic() - self.t_start
            reszta = t_min - time.monotonic()
            if reszta > 0:
                time.sleep(reszta)
                self.ready.clear()

    def stop(self):
        self.running = False
        try:
            self.pipe.stop()
        except Exception:
            pass


def kalibruj(cam):
    for _ in range(15):
        cam.next_disparity(2.0)
    wyniki = []
    for _ in range(30):
        d = cam.next_disparity(2.0)
        if d is None:
            continue
        try:
            wyniki.append(ts.estimate_floor(cam.layout, d))
        except ValueError as e:
            print(e, flush=True)
    cam.stop()
    if not wyniki:
        print("brak wyniku kalibracji", flush=True)
        return
    w = np.median(np.array(wyniki), axis=0)
    print("--cam-height %.4f --pitch-deg %.2f --roll-deg %.2f  (z %d klatek)"
          % (w[0], math.degrees(w[1]), math.degrees(w[2]), len(wyniki)), flush=True)


def main():
    args = parse_args()
    cv2.setNumThreads(args.threads)
    cam = Kamera(args)
    cam.start()
    if args.kalibruj:
        kalibruj(cam)
        return
    if args.skan:
        threading.Thread(target=cam.scan_loop, daemon=True).start()
    t_last = time.monotonic()
    p_last = s_last = 0
    sg_last = 0.0
    try:
        while True:
            time.sleep(args.raport)
            now = time.monotonic()
            dt = now - t_last
            ns = cam.n_scan - s_last
            ms = 1000.0 * (cam.t_sgbm - sg_last) / ns if ns else 0.0
            print("poza %.0f Hz | skan %.1f Hz (%.0f ms) | pewnosc %d | x %.2f y %.2f"
                  % ((cam.n_pose - p_last) / dt, ns / dt, ms, cam.conf, cam.pos[0], cam.pos[1]),
                  flush=True)
            t_last, p_last, s_last, sg_last = now, cam.n_pose, cam.n_scan, cam.t_sgbm
    except KeyboardInterrupt:
        pass
    finally:
        cam.stop()


if __name__ == "__main__":
    main()
