# -*- coding: utf-8 -*-
"""逐点残差对比：哪些点在 dx=-1 赢过 dx=2。"""
import sys, math, random
sys.path.insert(0, 'tools')
import slam_bench as sb

sT = sb.corridor_segments(True)

def frame_pts(x, rng):
    sc = sb.make_scan(x, 0, 0.0, sT, rng)
    return sb.scan_to_2d(sc)[::2]

map_pts, map_nrms = [], []
for xs in (26.0, 28.0, 30.0):
    pts = frame_pts(xs, random.Random(int(xs)))
    nr = sb._normals(pts)
    for (px, py), nrm in zip(pts, nr):
        map_pts.append((px + (xs - 30.0), py))
        map_nrms.append(nrm)
cur = frame_pts(32.0, random.Random(32))
grid = sb._rasterize(map_pts, sb.CSM_CELL)

def residuals(tx):
    out = []
    for (px, py) in cur:
        qx, qy = tx + px, py
        ix = int(math.floor(qx / sb.CSM_CELL))
        iy = int(math.floor(qy / sb.CSM_CELL))
        best_res = 1e18
        for ddx in (-1, 0, 1):
            for ddy in (-1, 0, 1):
                for j in grid.get((ix + ddx, iy + ddy), ()):
                    nrm = map_nrms[j]
                    if nrm is None:
                        continue
                    gx, gy = map_pts[j]
                    if (qx - gx) ** 2 + (qy - gy) ** 2 >= 0.25:
                        continue
                    res = abs(nrm[0] * (qx - gx) + nrm[1] * (qy - gy))
                    if res < best_res:
                        best_res = res
        out.append((px, py, best_res))
    return out

r_m1 = residuals(-1.0)
r_p2 = residuals(2.0)
print('cur n=%d' % len(cur))
print('px     py    res(-1)  res(+2)')
flip = 0
for (px, py, a), (_, _, b) in zip(r_m1, r_p2):
    ca = max(0, 1 - a / 0.3) if a < 0.3 else 0
    cb = max(0, 1 - b / 0.3) if b < 0.3 else 0
    mark = ''
    if ca - cb > 0.3:
        mark = '  <<< prefers -1'
        flip += 1
    if mark or abs(ca - cb) > 0.05:
        print('%6.2f %5.2f  %6.3f  %6.3f  dcred=%+.2f%s' % (px, py, a, b, ca - cb, mark))
print('points strongly preferring -1:', flip)
print('total credit: -1 = %.2f  +2 = %.2f' % (
    sum(max(0, 1 - a/0.3) if a < 0.3 else 0 for _,_,a in r_m1),
    sum(max(0, 1 - a/0.3) if a < 0.3 else 0 for _,_,a in r_p2)))
