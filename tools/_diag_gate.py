"""诊断：门控通过率、分数比、逐步 dx 估计。"""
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

map_pts, map_nrms = [], []
last_motion = (2.0, 0.0, 0.0)
rows = []
for k in range(n):
    x, y, yaw = gt[k]
    scan = sb.make_scan(x, y, yaw, segs, rng)
    cur_pts = sb.scan_to_2d(scan)
    if map_pts:
        dst_pts = [(px, py) for (px, py, _, _) in map_pts]
        nrms = [(nx, ny) for (_, _, nx, ny) in map_pts]
        cur_match = [p for p in cur_pts if p[0] ** 2 + p[1] ** 2 < 144.0]
        lines = sb._extract_lines(dst_pts, nrms)
        dx, dy, dyaw, sc = sb._csm_search(cur_match, None, dst_pts, nrms,
                                          last_motion, lines=lines)
        px, py, pyaw = gt[k - 1]
        c, s = math.cos(pyaw), math.sin(pyaw)
        ex = (x - px) * c + (y - py) * s
        ratio = sc / max(len(cur_match), 1)
        rows.append((k, sc, len(cur_match), ratio, dx, ex, len(lines)))
        if ratio >= 0.85:
            last_motion = (min(max(dx, 0.5), 3.0), dy, dyaw)
    nr = sb._normals(cur_pts)
    for (p, nrm) in zip(cur_pts, nr):
        qx = p[0] * math.cos(yaw) - p[1] * math.sin(yaw) + x
        qy = p[0] * math.sin(yaw) + p[1] * math.cos(yaw) + y
        map_pts.append((qx, qy, nrm[0] if nrm else 0.0, nrm[1] if nrm else 1.0))
    if len(map_pts) > 30000:
        map_pts = map_pts[-30000:]

print('k  score  ncur  ratio   dx_est  dx_true lines  gate')
for k, sc, nc, ratio, dx, ex, nl in rows[:25]:
    flag = 'PASS' if ratio >= 0.85 else 'FAIL'
    print('%2d %7.1f %5d %6.3f %7.3f %7.3f %3d  %s' % (k, sc, nc, ratio, dx, ex, nl, flag))
gpass = sum(1 for t in rows if t[3] >= 0.85)
print('gate pass: %d/%d' % (gpass, len(rows)))
print('ratio range: %.3f - %.3f' % (min(t[3] for t in rows), max(t[3] for t in rows)))
