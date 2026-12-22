# -*- coding: utf-8 -*-
"""逐步诊断 run_slam 内环：真值运动 vs 估计运动 vs 得分。"""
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

est_poses = [gt[0]]
last_motion = (2.0, 0.0, 0.0)
map_pts = []
M_CAP = 4 * 121
print(' k   true_dx  est_dx   err   score  nlines  nmap')
for k in range(n):
    x, y, yaw = gt[k]
    scan = sb.make_scan(x, y, yaw, segs, rng)
    cur_pts = sb.scan_to_2d(scan)
    cur_match = [(px, py) for (px, py) in cur_pts if px*px+py*py < 144.0]
    if map_pts:
        dst_pts = [(px, py) for (px, py, _, _) in map_pts]
        nrms = [(nx, ny) for (_, _, nx, ny) in map_pts]
        lines = sb._extract_lines(dst_pts, nrms)
        dx, dy, dyaw, sc = sb._csm_search(cur_match, None, dst_pts, nrms, last_motion, lines=lines)
        if sc < 0.3 * len(cur_match):
            dx, dy, dyaw = last_motion
        dx = min(max(dx, last_motion[0]-0.8), last_motion[0]+0.8)
        dy = min(max(dy, last_motion[1]-0.4), last_motion[1]+0.4)
        dyaw = min(max(dyaw, last_motion[2]-0.05), last_motion[2]+0.05)
        last_motion = (dx, dy, dyaw)
        lx, ly, lyaw = est_poses[-1]
        c, s = math.cos(lyaw), math.sin(lyaw)
        est_poses.append((lx+dx*c-dy*s, ly+dx*s+dy*c, lyaw+dyaw))
        new_map = []
        ci, si = math.cos(-dyaw), math.sin(-dyaw)
        for (px, py, nx, ny) in map_pts:
            rx, ry = px-dx, py-dy
            qx, qy = rx*ci-ry*si, rx*si+ry*ci
            mx, my = nx*ci-ny*si, nx*si+ny*ci
            new_map.append((qx, qy, mx, my))
        map_pts = new_map
        # true motion in prev frame
        px0, py0, pyaw0 = gt[k-1]
        c0, s0 = math.cos(pyaw0), math.sin(pyaw0)
        tex = (x-px0)*c0 + (y-py0)*s0
        if k <= 16 or abs(dx-tex) > 0.3:
            print('%2d   %6.3f  %6.3f  %+.3f  %6.1f  %4d  %4d' % (k, tex, dx, dx-tex, sc, len(lines), len(map_pts)))
    nrms_cur = sb._normals(cur_pts)
    for j, (px, py) in enumerate(cur_pts):
        if nrms_cur[j] is not None:
            map_pts.append((px, py, nrms_cur[j][0], nrms_cur[j][1]))
    if len(map_pts) > M_CAP:
        map_pts = map_pts[-M_CAP:]
