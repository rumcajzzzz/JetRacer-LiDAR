import base64
import json
import math
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

LIVE = os.path.expanduser('~/logi/live.json')
OWAL = os.path.expanduser('~/kalib/owal.json')
HTML = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'podglad.html')

state = {'cm': None, 'cm_ver': 0, 'pose': None, 'scan': [], 'kscan': [], 'trail': []}
lock = threading.Lock()


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def main():
    rclpy.init()
    node = rclpy.create_node('podglad')
    buf = Buffer()
    TransformListener(buf, node)
    last_scan = {'m': None}
    last_k = {'m': None, 't': 0.0}

    def on_cm(m):
        data = bytes((v if v >= 0 else 255) for v in m.data)
        with lock:
            state['cm'] = {'w': m.info.width, 'h': m.info.height, 'res': m.info.resolution,
                           'ox': m.info.origin.position.x, 'oy': m.info.origin.position.y,
                           'data': base64.b64encode(data).decode()}
            state['cm_ver'] += 1

    node.create_subscription(OccupancyGrid, '/costmap', on_cm,
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                        reliability=ReliabilityPolicy.RELIABLE))
    node.create_subscription(LaserScan, '/scan', lambda m: last_scan.__setitem__('m', m), qos_profile_sensor_data)

    def on_k(m):
        last_k['m'], last_k['t'] = m, time.monotonic()

    node.create_subscription(LaserScan, '/camera_scan', on_k, qos_profile_sensor_data)

    def points(m, frame, step, rmax):
        out = []
        try:
            tl = buf.lookup_transform('map', frame, Time(), Duration(seconds=0.05))
        except Exception:
            return out
        lx, ly, lyaw = tl.transform.translation.x, tl.transform.translation.y, yaw_of(tl.transform.rotation)
        for k in range(0, len(m.ranges), step):
            r = m.ranges[k]
            if math.isfinite(r) and m.range_min < r < rmax:
                a = lyaw + m.angle_min + k * m.angle_increment
                out.append((round(lx + r * math.cos(a), 3), round(ly + r * math.sin(a), 3)))
        return out

    def tick():
        try:
            t = buf.lookup_transform('map', 'base_link', Time(), Duration(seconds=0.05))
            pose = (t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation))
        except Exception:
            pose = None
        m = last_scan['m']
        pts = points(m, 'laser', 2, 4.0) if m is not None else []
        km = last_k['m']
        kpts = points(km, km.header.frame_id, 1, km.range_max + 0.01) if km is not None and time.monotonic() - last_k['t'] < 1.0 else []
        with lock:
            state['pose'] = pose
            state['scan'] = pts
            state['kscan'] = kpts
            if pose is not None:
                tr = state['trail']
                if not tr or math.hypot(tr[-1][0] - pose[0], tr[-1][1] - pose[1]) > 0.02:
                    tr.append((round(pose[0], 3), round(pose[1], 3)))
                    del tr[:-3000]

    node.create_timer(0.2, tick)

    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def send(self, body, ctype='application/json'):
            b = body.encode() if isinstance(body, str) else body
            self.send_response(200)
            self.send_header('Content-Type', ctype)
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Content-Length', str(len(b)))
            self.end_headers()
            self.wfile.write(b)

        def do_GET(self):
            if self.path == '/':
                self.send(open(HTML, 'rb').read(), 'text/html; charset=utf-8')
            elif self.path == '/owal':
                self.send(open(OWAL).read())
            elif self.path.startswith('/cm'):
                with lock:
                    self.send(json.dumps(dict(state['cm'] or {}, ver=state['cm_ver'])))
            elif self.path == '/stan':
                live = None
                try:
                    live = json.load(open(LIVE))
                    if time.time() - live.get('t', 0) > 3:
                        live['stary'] = True
                except Exception:
                    pass
                with lock:
                    self.send(json.dumps({'pose': state['pose'], 'scan': state['scan'], 'kscan': state['kscan'], 'trail': state['trail'],
                                          'cm_ver': state['cm_ver'], 'live': live}))
            elif self.path == '/reset':
                with lock:
                    state['trail'] = []
                self.send('{}')
            else:
                self.send_error(404)

    srv = ThreadingHTTPServer(('0.0.0.0', 8080), H)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    print('podglad: http://<adres Wi-Fi RP4>:8080', flush=True)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    srv.shutdown()


if __name__ == '__main__':
    main()
