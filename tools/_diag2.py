# -*- coding: utf-8 -*-
"""细粒度诊断：dx=0 vs dx=2 的匹配统计。"""
import sys, math, random
sys.path.insert(0, 'tools')
import slam_bench as sb

print('CSM_CELL =', sb.CSM_CELL)
sT = sb.corridor_segments(True)

def frame_pts(x, rng):
    sc = sb.make_scan(x, 0, 0.0, sT, rng)
    return sb.scan_to_2d(sc)[::2]

map_pts = []
for xs in (26.0, 28.0, 30.0):
    for (px, py) in frame_pts(xs, random.Random(int(xs))):
        map_pts.append((px + (xs - 30.0), py))
cur = frame_pts(32.0, random.Random(32))

grid = sb._rasterize(map_pts, sb.CSM_CELL)
nrms = sb._normals(map_pts)
print('map pts:', len(map_pts), 'cur pts:', len(cur))
print('normals None fraction:', sum(1 for n in nrms if n is None), '/', len(nrms))

def detail(tx):
    c = s = 1.0; tyaw = 0.0
    c, s = 1.0, 0.0
    found = cred = 0
    res_list = []
    for (px, py) in cur:
        qx = tx + px * c - py * s
        qy = py
        ix = int(math.floor(qx / sb.CSM_CELL))
        iy = int(math.floor(qy / sb.CSM_CELL))
        best_d2 = 1e18; best_j = -1
        for ddx in (-1, 0, 1):
            for ddy in (-1, 0, 1):
                for j in grid.get((ix + ddx, iy + ddy), ()):
                    gx, gy = map_pts[j]
                    d2 = (qx - gx) ** 2 + (qy - gy) ** 2
                    if d2 < best_d2:
                        best_d2 = d2; best_j = j
        if best_j < 0 or best_d2 >= 0.25:
            continue
        found += 1
        nrm = nrms[best_j]
        if nrm is None:
            continue
        nx, ny = nrm
        res = abs(nx * (qx - map_pts[best_j][0]) + ny * (qy - map_pts[best_j][1]))
        if res < 0.3:
            cred += 1
            res_list.append(round(res, 3))
    return found, cred, res_list[:6]

for tx in (0.0, 2.0, -1.0):
    f, cr, rl = detail(tx)
    print('tx=%.1f: nn_found=%d credited=%d sample_res=%s score=%.3f' % (tx, f, cr, rl, sb._score(cur, grid, sb.CSM_CELL, tx, 0.0, 0.0, normals=nrms, dst=map_pts)))
