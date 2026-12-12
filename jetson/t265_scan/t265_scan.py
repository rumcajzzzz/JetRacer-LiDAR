# -*- coding: utf-8 -*-
"""T265 -> mapa dysparycji -> chmura punktow -> skan 2D "jak z LiDAR-a".

Uklad wyniku (jak w ROS): x do przodu, y w lewo, z w gore [m].
Poczatek ukladu: lewa soczewka T265 (fisheye 1), z = 0 na podlodze.
Skan: ranges[i] to najblizsza przeszkoda dla kata
      angle_min + i * angle_increment (0 = na wprost, dodatnie = w lewo),
      inf = brak przeszkody.

Wydajnosc: cala geometria (promienie, katy, ktore piksele moga byc
przeszkoda) liczona jest raz w konstruktorze. Na klatke zostaje kilka
operacji na tablicach NumPy. Remap i SGBM licza tylko pas wierszy, w ktorym
moze byc przeszkoda (geo.roi).

Python 3.6 / NumPy 1.19 / OpenCV 4.1 (Jetson Nano, JetPack 4.5).
"""
import math
import socket
import struct

import cv2
import numpy as np

OBSTACLE_BGR = (0, 0, 255)


# ---------------------------------------------------------------------------
# Uklad obrazu po rektyfikacji
# ---------------------------------------------------------------------------
class StereoLayout(object):
    """Rozmiar i parametry wyprostowanego obrazu oraz zakres SGBM.

    Jak w przykladzie librealsense t265_stereo.py: obraz jest poszerzony
    z lewej o (minDisparity + numDisparities) kolumn, ktore SGBM i tak
    zostawia puste. Dzieki temu poprawne kolumny pokrywaja cale fov_deg.
    """

    def __init__(self, baseline, valid_width=256, height=192, fov_deg=90.0,
                 depth_near=0.13, depth_far=1.2):
        self.baseline = float(baseline)
        self.valid_width = int(valid_width)
        self.height = int(height)
        self.f = valid_width / 2.0 / math.tan(math.radians(fov_deg) / 2.0)
        fb = self.f * self.baseline
        # SGBM musi szukac od 0: obiekty dalsze niz zasieg maja male dysparycje
        # i przy wezszym zakresie SGBM dopasowuje je na sile w zlym miejscu
        # (falszywe bliskie przeszkody, np. zaslona w paski 2 m dalej).
        self.min_disparity = 0
        self.num_disparities = int(16 * math.ceil(fb / depth_near / 16.0))
        self.valid_u_min = self.min_disparity + self.num_disparities
        self.width = self.valid_width + self.valid_u_min
        self.cx = self.valid_u_min + (self.valid_width - 1) / 2.0
        self.cy = (self.height - 1) / 2.0
        # zakres glebi, w ktorym szukamy przeszkod
        self.depth_min = fb / (self.min_disparity + self.num_disparities)
        self.depth_max = float(depth_far)


def _rays(layout, pitch=0.0, roll=0.0):
    """Promienie (fwd, left, up) w ukladzie pojazdu, na jednostke glebi Z kamery.
    pitch > 0: kamera patrzy w dol; roll > 0: obrot wokol osi do przodu."""
    u = np.arange(layout.width, dtype=np.float64)
    v = np.arange(layout.height, dtype=np.float64)
    x = ((u - layout.cx) / layout.f)[None, :]            # w prawo
    y = ((v - layout.cy) / layout.f)[:, None]            # w dol
    shape = (layout.height, layout.width)
    fwd = np.ones(shape)
    left = np.broadcast_to(-x, shape).copy()
    up = np.broadcast_to(-y, shape).copy()
    cr, sr = math.cos(roll), math.sin(roll)
    left, up = cr * left - sr * up, sr * left + cr * up
    cp, sp = math.cos(pitch), math.sin(pitch)
    fwd, up = cp * fwd + sp * up, -sp * fwd + cp * up
    return fwd, left, up


# ---------------------------------------------------------------------------
# Dysparycja -> skan 2D / chmura punktow
# ---------------------------------------------------------------------------
class ScanGeometry(object):
    def __init__(self, layout, cam_height=0.06, pitch=0.0, roll=0.0,
                 z_min=0.015, z_max=0.25, r_min=0.2, r_max=1.0,
                 angle_step=math.radians(1.0), min_hits=3):
        self.layout = layout
        self.cam_height = float(cam_height)
        self.z_min, self.z_max = float(z_min), float(z_max)
        self.r_min, self.r_max = float(r_min), float(r_max)
        self.min_hits = int(min_hits)
        self.fb = layout.f * layout.baseline

        fwd, left, up = _rays(layout, pitch, roll)
        k = np.hypot(fwd, left)          # zasieg poziomy na jednostke Z
        ang = np.arctan2(left, fwd)
        h = self.cam_height

        # Dla kazdego piksela: przedzial glebi Z, w ktorym punkt bylby przeszkoda.
        with np.errstate(divide="ignore", invalid="ignore"):
            lo = np.maximum(self.r_min / k, layout.depth_min)
            hi = np.minimum(self.r_max / k, layout.depth_max)
            pos, neg = up > 1e-9, up < -1e-9
            lo = np.where(pos, np.maximum(lo, (self.z_min - h) / up), lo)
            hi = np.where(pos, np.minimum(hi, (self.z_max - h) / up), hi)
            lo = np.where(neg, np.maximum(lo, (self.z_max - h) / up), lo)
            hi = np.where(neg, np.minimum(hi, (self.z_min - h) / up), hi)
        flat_ok = self.z_min <= h <= self.z_max
        feasible = (lo <= hi) & (pos | neg | flat_ok)
        feasible[:, :layout.valid_u_min] = False
        if not feasible.any():
            raise ValueError("Zadne piksele nie moga zawierac przeszkody - sprawdz parametry")

        rows = np.flatnonzero(feasible.any(axis=1))
        self.roi = (int(rows[0]), int(rows[-1]) + 1)
        z_lo, z_hi = lo[feasible].min(), hi[feasible].max()
        self.disparity_range = (self.fb / z_hi, self.fb / z_lo)

        # Wiazki skanu
        a_lo, a_hi = ang[feasible].min(), ang[feasible].max()
        self.n_beams = int(math.floor((a_hi - a_lo) / angle_step)) + 1
        self.angle_increment = float(angle_step)
        self.angle_min = float(a_lo + angle_step / 2.0)
        beam = np.minimum(((ang - a_lo) / angle_step).astype(np.int64), self.n_beams - 1)

        # Tylko piksele z pasa ROI, ktore moga byc przeszkoda, posortowane po wiazce
        v0, v1 = self.roi
        f_roi = feasible[v0:v1]
        idx = np.flatnonzero(f_roi.ravel())
        b = beam[v0:v1].ravel()[idx]
        order = np.argsort(b, kind="stable")
        self._idx = idx[order]
        b = b[order]
        self._starts = np.concatenate(([0], np.flatnonzero(np.diff(b)) + 1))
        self._beams = b[self._starts]
        f32 = np.float32
        self._up = up[v0:v1].ravel()[self._idx].astype(f32)
        self._k = k[v0:v1].ravel()[self._idx].astype(f32)
        self._fwd = fwd[v0:v1].ravel()[self._idx].astype(f32)
        self._left = left[v0:v1].ravel()[self._idx].astype(f32)
        self._roi_size = (v1 - v0) * layout.width

    def _depth_valid(self, disp_roi):
        d = np.ascontiguousarray(disp_roi, dtype=np.float32).ravel()
        if d.size != self._roi_size:
            raise ValueError("Dysparycja musi miec ksztalt pasa ROI (%d wierszy x %d)"
                             % (self.roi[1] - self.roi[0], self.layout.width))
        d = d[self._idx]
        z = np.float32(self.fb) / np.maximum(d, np.float32(1e-3))   # d<=0 -> bardzo daleko
        h = np.float32(self.cam_height) + z * self._up
        r = z * self._k
        valid = (h >= self.z_min) & (h <= self.z_max) & (r >= self.r_min) & (r <= self.r_max)
        return z, h, r, valid

    def scan(self, disp_roi):
        """Dysparycja pasa ROI (float32, px) -> ranges float32 (n_beams,)."""
        _, _, r, valid = self._depth_valid(disp_roi)
        r = np.where(valid, r, np.float32(np.inf))
        mins = np.minimum.reduceat(r, self._starts)
        hits = np.add.reduceat(valid.astype(np.int32), self._starts)
        out = np.full(self.n_beams, np.inf, dtype=np.float32)
        out[self._beams] = np.where(hits >= self.min_hits, mins, np.inf)
        return out

    def points(self, disp_roi):
        """Chmura punktow przeszkod (N, 3): x do przodu, y w lewo, z nad podloga."""
        z, h, _, valid = self._depth_valid(disp_roi)
        z = z[valid]
        return np.stack([z * self._fwd[valid], z * self._left[valid], h[valid]], axis=1)


def make_sgbm(layout, block=5, uniqueness=25, speckle_window=150, speckle_range=1):
    return cv2.StereoSGBM_create(
        minDisparity=layout.min_disparity, numDisparities=layout.num_disparities,
        blockSize=block, P1=8 * block ** 2, P2=32 * block ** 2,
        disp12MaxDiff=1, uniquenessRatio=uniqueness,
        speckleWindowSize=speckle_window, speckleRange=speckle_range,
        mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY)


def postprocess_disparity(raw16, min_disparity, median_ksize=5):
    """Wynik SGBM (int16, x16) -> float32 w pikselach z ulamkami; brak danych = 0."""
    d = raw16.astype(np.float32) * np.float32(1.0 / 16.0)
    d[d < min_disparity] = 0.0
    if median_ksize:
        d = cv2.medianBlur(d, median_ksize)
    return d


def estimate_floor(layout, disp_full, max_dist=1.5, inlier_tol=0.01):
    """Z klatki z pusta podloga: (wysokosc kamery [m], pitch [rad], roll [rad]).
    disp_full: dysparycja calego obrazu (layout.height x layout.width)."""
    fwd, left, up = _rays(layout)
    d = np.asarray(disp_full, dtype=np.float64)
    with np.errstate(divide="ignore"):
        z = np.where(d > 0, layout.f * layout.baseline / np.maximum(d, 1e-6), np.inf)
    sel = (d > 0) & (z < max_dist) & (up < -0.02)
    sel[:, :layout.valid_u_min] = False
    p = np.stack([fwd[sel] * z[sel], left[sel] * z[sel], up[sel] * z[sel]], axis=1)
    if len(p) < 100:
        raise ValueError("Za malo punktow podlogi (%d) - czy kamera widzi podloge?" % len(p))
    for _ in range(2):
        c = p.mean(axis=0)
        n = np.linalg.svd(p - c, full_matrices=False)[2][-1]
        if n[2] < 0:
            n = -n
        keep = np.abs((p - c).dot(n)) < inlier_tol
        if keep.sum() < 100:
            break
        p = p[keep]
    c = p.mean(axis=0)
    n = np.linalg.svd(p - c, full_matrices=False)[2][-1]
    if n[2] < 0:
        n = -n
    height = float(-n.dot(c))
    pitch = math.atan2(-n[0], math.hypot(n[1], n[2]))
    roll = math.atan2(n[1], n[2])
    return height, pitch, roll


# ---------------------------------------------------------------------------
# Wysylka skanu po UDP (odbiera rpi/t265_scan_bridge.py -> ROS2 LaserScan)
# ---------------------------------------------------------------------------
# Format (little-endian): magic "T2S1", seq uint32, angle_min, angle_increment,
# range_min, range_max (float32), n uint16, potem n x float32 (inf = brak).
SCAN_MAGIC = b"T2S1"
_SCAN_HEADER = struct.Struct("<4sIffffH")


def pack_scan(geo, ranges, seq):
    head = _SCAN_HEADER.pack(SCAN_MAGIC, seq & 0xFFFFFFFF, geo.angle_min, geo.angle_increment,
                             geo.r_min, geo.r_max, len(ranges))
    return head + np.asarray(ranges, dtype="<f4").tobytes()


class ScanSender(object):
    """ScanSender("192.168.0.20:5005").send(geo, ranges) - jeden pakiet na skan."""

    def __init__(self, target):
        host, port = target.rsplit(":", 1)
        self.addr = (host, int(port))
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.seq = 0

    def send(self, geo, ranges):
        try:
            self.sock.sendto(pack_scan(geo, ranges, self.seq), self.addr)
        except OSError:
            pass   # chwilowy brak sieci nie moze zatrzymac pomiaru
        self.seq += 1

    def close(self):
        self.sock.close()


# ---------------------------------------------------------------------------
# Lekki podglad (OpenCV, bez matplotlib)
# ---------------------------------------------------------------------------
def render_scan(geo, ranges, size=200, view_range=1.2):
    """Widok z gory: auto u dolu na srodku, przod do gory. Zwraca obraz BGR."""
    img = np.zeros((size, size, 3), np.uint8)
    ox, oy = size // 2, size - 1
    scale = (size - 1) / float(view_range)
    step = 0.25
    r = step
    while r <= view_range + 1e-6:
        cv2.circle(img, (ox, oy), int(round(r * scale)), (60, 60, 60), 1)
        r += step
    for a in (geo.angle_min, geo.angle_min + (geo.n_beams - 1) * geo.angle_increment):
        ex = int(round(ox - math.sin(a) * view_range * scale))
        ey = int(round(oy - math.cos(a) * view_range * scale))
        cv2.line(img, (ox, oy), (ex, ey), (90, 90, 90), 1)
    ang = geo.angle_min + np.arange(len(ranges)) * geo.angle_increment
    ok = np.isfinite(ranges)
    xs = np.round(ox - np.sin(ang[ok]) * ranges[ok] * scale).astype(int)
    ys = np.round(oy - np.cos(ang[ok]) * ranges[ok] * scale).astype(int)
    for x, y in zip(xs, ys):
        cv2.circle(img, (int(x), int(y)), 2, OBSTACLE_BGR, -1)
    cv2.rectangle(img, (ox - 4, oy - 6), (ox + 4, oy), (0, 200, 0), -1)
    return img


def render_disparity(layout, disp_roi):
    """Dysparycja pasa ROI jako obraz BGR (stala skala, bez lewych pustych kolumn)."""
    d = disp_roi[:, layout.valid_u_min:]
    top = float(layout.min_disparity + layout.num_disparities)
    g = np.clip(d * (255.0 / top), 0, 255).astype(np.uint8)
    return cv2.applyColorMap(g, cv2.COLORMAP_JET)


# ---------------------------------------------------------------------------
# Kamera T265 (wymaga podlaczonego urzadzenia)
# ---------------------------------------------------------------------------
def _import_realsense():
    import ctypes
    import sys
    try:  # jak w notebookach: bez tego pyrealsense2 potrafi sie wysypac na Nano
        ctypes.CDLL("/usr/lib/aarch64-linux-gnu/libgomp.so.1", mode=ctypes.RTLD_GLOBAL)
    except OSError:
        pass
    for p in ("/usr/local/lib", "/usr/local/lib/python3.6/pyrealsense2"):
        if p not in sys.path:
            sys.path.append(p)
    import pyrealsense2 as rs
    return rs


class T265Stereo(object):
    """Otwiera T265 i zwraca dysparycje pasa ROI dla kolejnych par klatek.

    rows: (v0, v1) wierszy do liczenia; domyslnie geo.roi. Do estimate_floor
    podaj rows=(0, layout.height).
    """

    def __init__(self, layout_kwargs=None, geometry_kwargs=None, rows=None,
                 with_pose=False, median_ksize=5, sgbm_block=5,
                 uniqueness=25, speckle_window=150, speckle_range=1):
        rs = _import_realsense()
        self.rs = rs
        self.pipe = rs.pipeline()
        cfg = rs.config()
        cfg.enable_stream(rs.stream.fisheye, 1)
        cfg.enable_stream(rs.stream.fisheye, 2)
        if with_pose:
            cfg.enable_stream(rs.stream.pose)
        profile = self.pipe.start(cfg)
        try:
            left = profile.get_stream(rs.stream.fisheye, 1).as_video_stream_profile()
            right = profile.get_stream(rs.stream.fisheye, 2).as_video_stream_profile()
            ex = left.get_extrinsics_to(right)
            # librealsense trzyma rotacje kolumnami -> transpozycja (jak w t265_stereo.py)
            R = np.reshape(ex.rotation, (3, 3)).T
            T = np.array(ex.translation)
            self.layout = StereoLayout(baseline=abs(T[0]), **(layout_kwargs or {}))
            self.geometry = ScanGeometry(self.layout, **(geometry_kwargs or {}))
            L = self.layout
            self.rows = tuple(rows) if rows is not None else self.geometry.roi

            P1 = np.array([[L.f, 0, L.cx], [0, L.f, L.cy], [0, 0, 1]], dtype=np.float64)
            size = (L.width, L.height)
            self._maps = []
            for prof, Rr in ((left, np.eye(3)), (right, R)):
                i = prof.get_intrinsics()
                K = np.array([[i.fx, 0, i.ppx], [0, i.fy, i.ppy], [0, 0, 1]], dtype=np.float64)
                D = np.array(i.coeffs[:4], dtype=np.float64)
                mx, my = cv2.fisheye.initUndistortRectifyMap(K, D, Rr, P1, size, cv2.CV_32FC1)
                v0, v1 = self.rows
                # mapy tylko dla potrzebnych wierszy -> remap liczy mniej
                mx, my = cv2.convertMaps(np.ascontiguousarray(mx[v0:v1]),
                                         np.ascontiguousarray(my[v0:v1]), cv2.CV_16SC2)
                self._maps.append((mx, my))

            self.sgbm = make_sgbm(L, sgbm_block, uniqueness, speckle_window, speckle_range)
            self.median_ksize = median_ksize
            self._last_frame = -1
            self.pose = None
        except Exception:
            self.pipe.stop()
            raise

    def read(self, timeout_ms=1000):
        """Czeka na nowa pare klatek. Zwraca (dysparycja float32, timestamp_ms)."""
        while True:
            frames = self.pipe.wait_for_frames(timeout_ms)   # blokuje, nie mieli CPU
            f1 = frames.get_fisheye_frame(1)
            f2 = frames.get_fisheye_frame(2)
            if frames.get_pose_frame():
                self.pose = frames.get_pose_frame().get_pose_data()
            if not f1 or not f2:
                continue
            n = f1.get_frame_number()
            if n == self._last_frame:
                continue
            self._last_frame = n
            break
        (m1x, m1y), (m2x, m2y) = self._maps
        left = cv2.remap(np.asanyarray(f1.get_data()), m1x, m1y, cv2.INTER_LINEAR)
        right = cv2.remap(np.asanyarray(f2.get_data()), m2x, m2y, cv2.INTER_LINEAR)
        raw = self.sgbm.compute(left, right)
        disp = postprocess_disparity(raw, self.layout.min_disparity, self.median_ksize)
        return disp, f1.get_timestamp()

    def close(self):
        self.pipe.stop()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()
