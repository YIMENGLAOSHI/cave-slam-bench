# -*- coding: utf-8 -*-
"""诊断：scan-to-map 分数地形 + run_slam 逐步估计。"""
import sys, math, random
sys.path.insert(0, 'tools')
import slam_bench as sb

sT = sb.corridor_segments(True)

# 地图：x = 26, 28, 30 三帧，表达在 x=30 的帧里；cur = x=32
def frame_pts(x, yaw, rng):
    sc = sb.make_scan(x, 0, yaw, sT, rng)
    return sb.scan_to_2d(sc)[::2]

map_pts = []
map_nrms = []
for xs in (26.0, 28.0, 30.0):
    pts = frame_pts(xs, 0.0, random.Random(int(xs)))
    nr = sb._normals(pts)   # 每帧单独拟合法向（勿对拼接序列拟合）
    for (px, py), nrm in zip(pts, nr):
        map_pts.append((px + (xs - 30.0), py))
        map_nrms.append(nrm)
cur = [pt for pt in frame_pts(32.0, 0.0, random.Random(32)) if pt[0]**2 + pt[1]**2 < 144.0]

dst_pts = map_pts
grid = sb._rasterize(dst_pts, sb.CSM_CELL)
nrms = map_nrms
print('score landscape (true motion = 2.0):')
for dx in (-1.0, 0.0, 0.5, 1.0, 1.5, 2.0, 2.5, 3.0):
    sc = sb._score(cur, grid, sb.CSM_CELL, dx, 0.0, 0.0, normals=nrms, dst=dst_pts)
    print('  dx=%.1f -> %.3f' % (dx, sc))

res = sb._csm_search(cur, grid, dst_pts, nrms, (2.0, 0.0, 0.0))
print('search from init 2.0 ->', [round(v, 4) for v in res])
res = sb._csm_search(cur, grid, dst_pts, nrms, (0.5, 0.0, 0.0))
print('search from init 0.5 ->', [round(v, 4) for v in res])
