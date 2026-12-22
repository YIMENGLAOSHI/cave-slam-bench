"""单对+多帧地图的分数地形：峰位置 vs 真值。"""
import sys, math, random
sys.path.insert(0, 'tools')
import slam_bench as sb

sT = sb.corridor_segments(True)

def frame_pts(x, yaw=0.0, rng=None):
    return sb.scan_to_2d(sb.make_scan(x, 0.0, yaw, sT, rng))

# 三帧地图（GT 变换到 k-1=30 系）
map_pts, map_nrms = [], []
for xs in (26.0, 28.0, 30.0):
    pts = frame_pts(xs, 0.0, random.Random(int(xs)))
    nr = sb._normals(pts)
    for (px, py), nrm in zip(pts, nr):
        map_pts.append((px + (xs - 30.0), py))
        map_nrms.append(nrm)

cur = [p for p in frame_pts(32.0, 0.0, random.Random(32)) if p[0]**2 + p[1]**2 < 144.0]
dst_pts = [(px, py) for (px, py) in map_pts]
lines = sb._extract_lines(dst_pts, map_nrms)
print('lines %d  cur %d  map %d' % (len(lines), len(cur), len(map_pts)))
for L in sorted(lines, key=lambda L: -abs(L[4] - L[3]))[:8]:
    print('  n=(%.2f,%.2f) d=%.2f t=[%.1f,%.1f]' % (L[0], L[1], L[2], L[3], L[4]))

print('landscape (truth dx=2.0):')
for dx in [i * 0.25 for i in range(-4, 17)]:
    sc = sb._score(cur, lines, dx, 0.0, 0.0)
    mark = ' <== truth' if abs(dx - 2.0) < 1e-9 else ''
    print('  dx=%5.2f -> %7.3f%s' % (dx, sc, mark))

for init in ((2.0, 0, 0), (1.0, 0, 0), (0.0, 0, 0), (3.0, 0, 0)):
    res = sb._csm_search(cur, None, dst_pts, map_nrms, init, lines=lines)
    print('init', init, '-> dx=%.3f dy=%.3f da=%.4f sc=%.1f' % res)
