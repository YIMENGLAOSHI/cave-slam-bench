# -*- coding: utf-8 -*-
"""逐步诊断（线段地图版）：真值运动 vs 估计运动 vs 得分。"""
import sys, math, random
sys.path.insert(0, 'tools')
import slam_bench as sb

rng = random.Random(sb.SEED)
segs = sb.corridor_segments(True)
n = sb.N_SCANS
gt = []
x = 0.0
for k in range(n):
    if k > 0:
        x += 2.0 + 0.6 * math.sin(0.25 * k)
    gt.append((x, 0.0, math.radians(2.0) * math.sin(k * 0.35)))

last_motion = (2.0, 0.0, 0.0)
map_lines = []
M_CAP = 6 * 24
errs = []
print(' k   true_dx  est_dx   err   dy_err  da_err  score  nlines')
for k in range(n):
    x, y, yaw = gt[k]
    scan = sb.make_scan(x, y, yaw, segs, rng)
    cur_pts = sb.scan_to_2d(scan)
    cur_match = [p for p in cur_pts if p[0] ** 2 + p[1] ** 2 < 144.0]
    if map_lines:
        dx, dy, dyaw, sc = sb._csm_search(cur_match, None, None, None,
                                          last_motion, lines=map_lines)
        px, py, pyaw = gt[k - 1]
        c, s = math.cos(pyaw), math.sin(pyaw)
        ex = (x - px) * c + (y - py) * s
        ey = -(x - px) * s + (y - py) * c
        ea = yaw - pyaw
        if sc < 0.3 * len(cur_match):
            gate = 'GATE'
            dx, dy, dyaw = last_motion
        else:
            gate = '    '
            dx = min(max(dx, 0.3), 3.5)
            dy = min(max(dy, last_motion[1] - 0.4), last_motion[1] + 0.4)
            dyaw = min(max(dyaw, last_motion[2] - 0.05), last_motion[2] + 0.05)
            last_motion = (dx, dy, dyaw)
        print('%2d  %7.3f %7.3f %+7.3f %+7.3f %+7.3f %6.1f %4d %s' % (
            k, ex, dx, dx - ex, dy - ey, dyaw - ea, sc, len(map_lines), gate))
        errs.append(abs(dx - ex))
        map_lines = [sb._transform_line(L, dx, dy, dyaw) for L in map_lines]
    map_lines.extend(sb._segment_lines(cur_pts))
    if len(map_lines) > M_CAP:
        map_lines = map_lines[-M_CAP:]

import statistics
print('dx err mean=%.3f median=%.3f max=%.3f' % (
    statistics.mean(errs), statistics.median(errs), max(errs)))
print('steps with |err|>0.3:', sum(1 for e in errs if e > 0.3), '/', len(errs))
