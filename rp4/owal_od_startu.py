#!/usr/bin/env python3
import json
import math
import os
import shutil
import sys
import time

OWAL = os.path.expanduser('~/kalib/owal.json')
X, Y, KAT = 1.3279, 0.6315, -3.10
R, L = 0.69, 0.875


def owal(x, y, yaw_deg, korekta_deg=0.0):
    a = math.radians(yaw_deg + korekta_deg)
    return {
        'CX': round(x + math.cos(a) * X - math.sin(a) * Y, 4),
        'CY': round(y + math.sin(a) * X + math.cos(a) * Y, 4),
        'ANGLE_DEG': round(yaw_deg + korekta_deg + KAT, 2),
        'R': R, 'L': L, 'frame': 'map',
        'start_olka': {'x': round(x, 3), 'y': round(y, 3), 'yaw_deg': round(yaw_deg, 2)},
        'metoda': 'sztywno od miejsca startu, korekta %.1f st' % korekta_deg,
    }


def main():
    import kal_auto
    args = [a for a in sys.argv[1:] if a != 'zapisz']
    korekta = float(args[0]) if args else 0.0
    p = kal_auto.read_pose(1.5)
    if p is None:
        sys.exit('brak polozenia auta na mapie (TF map -> base_link)')
    if p[3] > 0.03:
        sys.exit('polozenie skacze o %.1f cm, powtorz' % (100 * p[3]))
    o = owal(p[0], p[1], p[2], korekta)
    print(json.dumps(o, indent=1))
    if 'zapisz' in sys.argv[1:]:
        if os.path.exists(OWAL):
            shutil.copy(OWAL, OWAL + time.strftime('.%Y%m%d_%H%M%S'))
        with open(OWAL, 'w') as f:
            json.dump(o, f, indent=1)
        print('zapisano', OWAL)


if __name__ == '__main__':
    main()
