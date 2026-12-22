# -*- coding: utf-8 -*-
"""重构：断点分割线段提取 + 线段地图（替换按角度/距离分桶法）。"""
import ast

p = 'tools/slam_bench.py'
t = open(p, encoding='utf-8').read()

old_extract = '''def _extract_lines(dst, normals, margin=0.5):
    """把地图点+法向压缩成线段集合 (nx, ny, d, tmin, tmax)。
    线段化是稀疏采样下唯一正确的关联：点到点 NN 只有与历史束角完全重合
    才有对应（重合假象），点到长线段则沿墙滑动平权（物理正确）。
    margin 默认取 50（实际无限长）：t 门控防错误关联的作用有限，
    而短 t 范围会把墙线切成 8 m 碎段，制造「tx 越大匹配越少」的单调假象。
    PCA 角度抖动的共线合并仍然必要。"""
    buckets = {}
    for (px, py), nrm in zip(dst, normals):
        if nrm is None:
            continue
        nx, ny = nrm
        ang = math.atan2(ny, nx) % math.pi
        d = nx * px + ny * py
        key = (round(ang / 0.12), round(d / 0.3))
        buckets.setdefault(key, []).append((nx, ny, d, px, py))
    lines = []
    for vals in buckets.values():
        nx = sum(v[0] for v in vals) / len(vals)
        ny = sum(v[1] for v in vals) / len(vals)
        d = sum(v[2] for v in vals) / len(vals)
        n = math.hypot(nx, ny)
        if n < 1e-9:
            continue
        nx, ny, d = nx / n, ny / n, d / n
        ts = [(-ny) * v[3] + nx * v[4] for v in vals]
        lines.append([nx, ny, d, min(ts) - margin, max(ts) + margin])

    # 共线合并
    merged = True
    while merged:
        merged = False
        for i in range(len(lines)):
            for j in range(i + 1, len(lines)):
                a, b = lines[i], lines[j]
                ang_a = math.atan2(a[1], a[0]) % math.pi
                ang_b = math.atan2(b[1], b[0]) % math.pi
                dang = abs(ang_a - ang_b)
                dang = min(dang, math.pi - dang)
                if dang < 0.06 and abs(a[2] - b[2]) < 0.2:
                    nxa, nya = a[0] + b[0], a[1] + b[1]
                    nn = math.hypot(nxa, nya)
                    lines[i] = [nxa / nn, nya / nn, (a[2] + b[2]) / 2.0,
                                min(a[3], b[3]), max(a[4], b[4])]
                    del lines[j]
                    merged = True
                    break
            if merged:
                break
    return [tuple(L) for L in lines]'''

new_extract = '''def _fit_line(seg):
    """PCA 拟合直线 → (nx, ny, d, tmin, tmax)。seg 为点列。"""
    m = len(seg)
    cx = sum(p[0] for p in seg) / m
    cy = sum(p[1] for p in seg) / m
    sxx = sum((p[0] - cx) ** 2 for p in seg)
    syy = sum((p[1] - cy) ** 2 for p in seg)
    sxy = sum((p[0] - cx) * (p[1] - cy) for p in seg)
    ang = 0.5 * math.atan2(2 * sxy, sxx - syy)
    nx, ny = -math.sin(ang), math.cos(ang)
    d = nx * cx + ny * cy
    ts = [(-ny) * p[0] + nx * p[1] for p in seg]
    return (nx, ny, d, min(ts), max(ts))


def _seg_residual(seg, line):
    nx, ny, d = line[0], line[1], line[2]
    return sum(abs(nx * p[0] + ny * p[1] - d) for p in seg) / len(seg)


def _segment_lines(pts, max_gap=1.2, max_res=0.06, min_pts=3, margin=0.2):
    """断点分割 + 分段 PCA（Diosi & Kleeman 2005 / Borges & Aldon 2000 风格）。

    沿束序生长线段：相邻点距 > max_gap 断，生长后 PCA 垂距残差 > max_res 断。
    每段一条线 (nx, ny, d, tmin, tmax)。掠射墙束距可达 1.0 m（25 m 处），
    max_gap 必须盖住它，否则长墙被切成碎段——早期按角度/距离分桶正是
    这样把墙拆碎、t 跨度只剩 8 m、制造「dx 越大分越低」单调假象的。
    """
    lines = []
    n = len(pts)
    seg_start = 0

    def flush(a, b):
        if b - a >= min_pts:
            L = _fit_line(pts[a:b])
            lines.append((L[0], L[1], L[2], L[3] - margin, L[4] + margin))

    for k in range(1, n):
        gap = math.hypot(pts[k][0] - pts[k - 1][0], pts[k][1] - pts[k - 1][1])
        if gap > max_gap:
            flush(seg_start, k)
            seg_start = k
            continue
        trial = pts[seg_start:k + 1]
        if len(trial) >= 3:
            L = _fit_line(trial)
            if _seg_residual(trial, L) > max_res:
                flush(seg_start, k)
                seg_start = k
    flush(seg_start, n)
    return lines


def _transform_line(line, dx, dy, dyaw):
    """线段从旧帧变换到新帧：p' = R(-dyaw)·(p - t)。"""
    nx, ny, d, tmin, tmax = line
    ci, si = math.cos(-dyaw), math.sin(-dyaw)
    # 线上两端点
    x1 = d * nx + tmin * (-ny)
    y1 = d * ny + tmin * nx
    x2 = d * nx + tmax * (-ny)
    y2 = d * ny + tmax * nx
    pts = []
    for (x, y) in ((x1, y1), (x2, y2)):
        rx, ry = x - dx, y - dy
        pts.append((rx * ci - ry * si, rx * si + ry * ci))
    L = _fit_line(pts)
    return (L[0], L[1], L[2], L[3] - 0.05, L[4] + 0.05)


def _extract_lines(dst, normals=None, margin=0.5):
    """兼容旧接口：对束序点列做断点分割（normals 忽略）。"""
    return _segment_lines(dst, margin=margin)'''

assert old_extract in t, 'old _extract_lines not found'
t = t.replace(old_extract, new_extract)

# ---- run_slam: 线段地图 ----
old_map = '''    map_pts = []      # [(x, y, nx, ny)]  上一帧坐标系
    for k in range(n_scans):
        x, y, yaw = gt_poses[k]
        scan = make_scan(x, y, yaw, segs, rng)
        pitches = PITCH_ANGLES if rotate else (0.0,)
        for p in pitches:
            cloud.extend(scan_to_points(scan, x, y, yaw, p))
        cur_pts = scan_to_2d(scan)           # 匹配用全束：柱面在 8–12 m 只有 2 点（4.5° 束距）
        # 距离门控：地图只含过去视角（前向覆盖截断），远掠射束在正向滑动时
        # 会整体掉出地图前缘，造成「tx 越大匹配越少」的单调假象。
        # r<12 m 保证重叠区完整（真实系统同理：远束横向分辨率差，做匹配要门控）。
        cur_match = [(px, py) for (px, py) in cur_pts if px * px + py * py < 144.0]
        if map_pts:
            dst_pts = [(px, py) for (px, py, _, _) in map_pts]
            nrms = [(nx, ny) for (_, _, nx, ny) in map_pts]
            lines = _extract_lines(dst_pts, nrms)
            dx, dy, dyaw, sc = _csm_search(cur_match, None, dst_pts, nrms,
                                           last_motion, lines=lines)
            # 门控：匹配太少 → 信先验（真实里程计的标准做法）。
            # 不做点到线 GN 精化：NN 关联在柱/墙交错处会把正确解拉偏
            #（本仓调参史：精化常使 ATE 变差），0.02 m / 0.001 rad 网格已够。
            if sc < 0.3 * len(cur_match):
                dx, dy, dyaw = last_motion
            # 信赖域：单步运动物理可达范围内（防 GN 发散复利）
            dx = min(max(dx, last_motion[0] - 0.8), last_motion[0] + 0.8)
            dy = min(max(dy, last_motion[1] - 0.4), last_motion[1] + 0.4)
            dyaw = min(max(dyaw, last_motion[2] - 0.05), last_motion[2] + 0.05)
            last_motion = (dx, dy, dyaw)
            lx, ly, lyaw = est_poses[-1]
            c, s = math.cos(lyaw), math.sin(lyaw)
            est_poses.append((lx + dx * c - dy * s,
                              ly + dx * s + dy * c,
                              lyaw + dyaw))
            # 地图换算到新帧坐标系：p_cur = T^-1(p_map)，T=(dx,dy,dyaw)
            new_map = []
            ci, si = math.cos(-dyaw), math.sin(-dyaw)
            for (px, py, nx, ny) in map_pts:
                rx, ry = px - dx, py - dy
                qx = rx * ci - ry * si
                qy = rx * si + ry * ci
                mx = nx * ci - ny * si
                my = nx * si + ny * ci
                new_map.append((qx, qy, mx, my))
            map_pts = new_map
        # 当前帧入图（法向由束序邻域拟合）
        nrms_cur = _normals(cur_pts)
        for j, (px, py) in enumerate(cur_pts):
            nrm = nrms_cur[j]
            if nrm is not None:
                map_pts.append((px, py, nrm[0], nrm[1]))
        # 限长
        if len(map_pts) > M_SCANS * 61:
            map_pts = map_pts[-M_SCANS * 61:]'''

new_map = '''    map_lines = []    # 线段地图 (nx, ny, d, tmin, tmax)，当前帧坐标系
    for k in range(n_scans):
        x, y, yaw = gt_poses[k]
        scan = make_scan(x, y, yaw, segs, rng)
        pitches = PITCH_ANGLES if rotate else (0.0,)
        for p in pitches:
            cloud.extend(scan_to_points(scan, x, y, yaw, p))
        cur_pts = scan_to_2d(scan)           # 匹配用全束：柱面在 8–12 m 只有 2 点
        # 距离门控：远掠射束横向分辨率差，只匹配 r<12 m
        cur_match = [(px, py) for (px, py) in cur_pts if px * px + py * py < 144.0]
        if map_lines:
            dx, dy, dyaw, sc = _csm_search(cur_match, None, None, None,
                                           last_motion, lines=map_lines)
            # 门控：匹配太少 → 信先验（真实里程计的标准做法）。
            if sc < 0.3 * len(cur_match):
                dx, dy, dyaw = last_motion
            # 信赖域 + 速度物理限幅：dx 必须为正（前向行驶不会倒车），
            # 否则一次失败通过先验复利崩塌到负速度（早期 bug）。
            dx = min(max(dx, 0.3), 3.5)
            dy = min(max(dy, last_motion[1] - 0.4), last_motion[1] + 0.4)
            dyaw = min(max(dyaw, last_motion[2] - 0.05), last_motion[2] + 0.05)
            last_motion = (dx, dy, dyaw)
            lx, ly, lyaw = est_poses[-1]
            c, s = math.cos(lyaw), math.sin(lyaw)
            est_poses.append((lx + dx * c - dy * s,
                              ly + dx * s + dy * c,
                              lyaw + dyaw))
            # 线段地图换算到新帧坐标系：T^-1 = 平移 -d 再转 -dyaw
            map_lines = [_transform_line(L, dx, dy, dyaw) for L in map_lines]
        # 当前帧线段入图（断点分割直接产出长墙线——不再分桶碎化）
        map_lines.extend(_segment_lines(cur_pts))
        if len(map_lines) > M_SCANS * 24:
            map_lines = map_lines[-M_SCANS * 24:]'''

assert old_map in t, 'old map block not found'
t = t.replace(old_map, new_map)

open(p, 'w', encoding='utf-8').write(t)
ast.parse(t)
print('refactor OK')
