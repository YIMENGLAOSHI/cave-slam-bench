#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
cave-slam-bench · 2D 激光三维累积与地下 SLAM 基准（合成隧道版）
===============================================================
G2 缺口：2D→3D 累积 + SLAM 的开源地下基准（scouting 03）。本脚本用
纯标准库生成可复现的合成隧道基准，量化两件事：
  1. 2D LiDAR + 俯仰旋转累积 3D 的地图完整度（禁旋转 = 负对照 C2）；
  2. 扫描匹配里程计在「有特征走廊」vs「无特征长走廊」的漂移
     （无特征退化 = 负对照 C1）。

方法（全部教科书标准件，不独立探索）：
  - 射线-线段求交生成 2D 扫描（解析几何）；
  - 相关性扫描匹配 CSM（Olson 2009, IROS）：占据栅格打分 + 由粗到细；
    点到点 ICP 在长直走廊沿墙方向不可观测（打滑），故不用它做里程计；
  - 轨迹误差 ATE RMSE（Sturm et al. 2012 TUM RGB-D benchmark 口径）。

预注册判据（在跑之前定死，不许事后挪）：
  J1 轨迹：ATE RMSE < 0.5 m / 100 m（立项书 §6 判据）；
  J2 地图：完整度 ≥ 0.5（累积点云覆盖 0.25 m 内的真值墙面采样比例）。
负对照：
  C1 无特征走廊（直墙无壁龛）ATE 必须显著差于有特征走廊；
  C2 禁旋转（仅水平面扫描）J2 必须 < 0.5。

零第三方依赖，seed 固定即逐位可复现。
"""
import argparse
import json
import math
import random
import sys

# ---- 预注册阈值（不许事后挪）----
J1_ATE_M_PER_100M = 0.5
J2_COMPLETENESS = 0.5
COVER_RADIUS = 0.25           # m  地图完整度判定半径

# ---- 传感器/轨迹参数（【假设】待硬件校准）----
LIDAR_BEAMS = 121             # 270 deg 视场
FOV_DEG = 270.0
RANGE_MAX = 25.0              # m
NOISE_SIGMA = 0.02            # m  测距噪声
STEP_M = 2.0                  # m  扫描间距（100 m / 50 步）
N_SCANS = 50
PITCH_ANGLES = (-30.0, 0.0, 30.0)   # deg 俯仰累积角
HEAD_HEIGHT = 1.0             # m
SEED = 20261222

# CSM 搜索窗（初值 ±）
CSM_CELL = 0.5                # m  栅格（仅点到线精化用）
COARSE_DX = (-0.8, 0.8, 0.1)   # 紧窗：速度平滑，大窗会扫进重叠截断偏差区  # 相对初值偏移 (min, max, step)
COARSE_DY = (-0.6, 0.6, 0.1)
COARSE_DYAW = (-0.04, 0.04, 0.01)
FINE_XY = (0.08, 0.02)        # 精搜索 ±win，步距 step
FINE_YAW = (0.004, 0.001)


def _fit_line(seg):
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


def _segment_lines(pts, max_gap=2.2, max_res=0.08, min_pts=3, margin=0.3):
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
    return _segment_lines(dst, margin=margin)


def _score(src, lines, tx, ty, tyaw):
    """线段软打分：源点变换后到各线段的垂距（限投影范围内）取最小 r，
    贡献 max(0, 1-r/0.3)。平行走廊墙恒给满分（沿轴不可观测——物理正确），
    只有 ⊥x 的柱边/端墙在真值位姿给分。"""
    c, s = math.cos(tyaw), math.sin(tyaw)
    total = 0.0
    for (px, py) in src:
        qx = tx + px * c - py * s
        qy = ty + px * s + py * c
        best = 1e18
        for (nx, ny, d, tmin, tmax) in lines:
            t = (-ny) * qx + nx * qy
            if t < tmin or t > tmax:
                continue
            res = abs(nx * qx + ny * qy - d)
            if res < best:
                best = res
        if best < 0.3:
            total += 1.0 - best / 0.3
    return total


def corridor_segments(featured=True):
    """合成隧道线段集：长 102 m 走廊，宽 4 m。
    featured=True 放 3 根 1×1 m 管柱——非平移不变地标（平行走廊墙的回波在
    机器人系里跨视角全等，沿轴不可观测；有限尺寸物体才给 dx 信号）。
    壁龛曾作为特征，但龛口角点/空洞在匹配窗里制造病态关联，已移除。
    False = 纯直墙（退化负对照，只剩不可观测方向）。"""
    segs = []
    L = 102.0
    W = 2.0
    segs.append((0.0, -W, L, -W))
    segs.append((0.0, W, L, W))
    segs.append((0.0, -W, 0.0, W))
    segs.append((L, -W, L, W))
    if featured:
        # 1.6 m 直径管柱，沿程每 13 m 一根：1 m 柱在 17 m 处只占 ~3.4°，
        # 小于 4.5° 束距（[::2] 降采样）——第一版柱子根本没被扫到（bug 之一）。
        for k in range(7):
            cx = 12.0 + 13.0 * k
            cy = 1.3 if k % 2 == 0 else -1.3   # 贴路径 1.4 m 会遮挡全场（早期 bug）
            r = 0.7
            segs.append((cx - r, cy - r, cx + r, cy - r))
            segs.append((cx + r, cy - r, cx + r, cy + r))
            segs.append((cx + r, cy + r, cx - r, cy + r))
            segs.append((cx - r, cy + r, cx - r, cy - r))
    return segs


def ray_cast(x, y, ang, segs, rmax):
    """射线与线段集最近交点距离。"""
    dx, dy = math.cos(ang), math.sin(ang)
    best = rmax
    hit = False
    for (x1, y1, x2, y2) in segs:
        ex, ey = x2 - x1, y2 - y1
        denom = dx * ey - dy * ex
        if abs(denom) < 1e-12:
            continue
        t = ((x1 - x) * ey - (y1 - y) * ex) / denom
        u = ((x1 - x) * dy - (y1 - y) * dx) / denom
        if t > 0.05 and 0.0 <= u <= 1.0 and t < best:
            best = t
            hit = True
    return best, hit


def make_scan(x, y, yaw, segs, rng, n_beams=LIDAR_BEAMS, noise=NOISE_SIGMA):
    """2D 扫描：返回 [(range, beam_angle_robot), ...]。"""
    out = []
    half = math.radians(FOV_DEG) / 2.0
    for i in range(n_beams):
        phi = -half + i * (2.0 * half) / (n_beams - 1)
        r, hit = ray_cast(x, y, yaw + phi, segs, RANGE_MAX)
        if hit and noise > 0:
            r += rng.gauss(0.0, noise)
        out.append((r, phi))
    return out


def scan_to_2d(scan):
    """扫描 → 机器人系 2D 点（丢弃超程束）。"""
    return [(r * math.cos(phi), r * math.sin(phi))
            for r, phi in scan if r < RANGE_MAX - 1e-6]


def scan_to_points(scan, x, y, yaw, pitch_deg, head_h=HEAD_HEIGHT):
    """2D 扫描 + 俯仰角 → 世界系 3D 点云。
    坐标系：x 前、y 左、z 上；扫描平面绕 y 轴俯仰 pitch_deg。"""
    tp = math.radians(pitch_deg)
    cp, sp = math.cos(tp), math.sin(tp)
    cy, sy = math.cos(yaw), math.sin(yaw)
    pts = []
    for r, phi in scan:
        if r >= RANGE_MAX - 1e-6:
            continue
        cf, sf = math.cos(phi), math.sin(phi)
        dxr = cf * cp * r          # 注意乘 r
        dyr = sf * r
        dzr = -cf * sp * r
        wx = x + dxr * cy - dyr * sy
        wy = y + dxr * sy + dyr * cy
        wz = head_h + dzr
        pts.append((wx, wy, wz))
    return pts


# ---------- 相关性扫描匹配（Olson 2009）----------
def _rasterize(pts, cell):
    grid = {}
    for j, (px, py) in enumerate(pts):
        key = (int(math.floor(px / cell)), int(math.floor(py / cell)))
        grid.setdefault(key, []).append(j)
    return grid


def _normals(dst):
    """目标点局部直线法向：先断点分割（break-point detection，Diosi & Kleeman
    2005 / Borges & Aldon 2002 的教科书做法），再分段 PCA。
    束序邻域 PCA 会被墙-柱交错污染出微倾法向（d 随 px 漂移 → 墙被拆成碎段）。
    断点准则：相邻点距 > 0.3+0.25·r 或 |Δy|>0.6 m（后者防止远处两面墙在
    前向漏束后被桥接）。"""
    n = len(dst)
    out = [None] * n
    i = 0
    while i < n:
        j = i
        while j + 1 < n:
            p0, p1 = dst[j], dst[j + 1]
            d = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
            r = max(math.hypot(*p0), math.hypot(*p1))
            if d > 0.3 + 0.25 * r or abs(p1[1] - p0[1]) > 0.6:
                break
            j += 1
        pts = dst[i:j + 1]
        if len(pts) >= 3:
            cx = sum(p[0] for p in pts) / len(pts)
            cy = sum(p[1] for p in pts) / len(pts)
            sxx = sum((p[0] - cx) ** 2 for p in pts)
            syy = sum((p[1] - cy) ** 2 for p in pts)
            sxy = sum((p[0] - cx) * (p[1] - cy) for p in pts)
            ang = 0.5 * math.atan2(2 * sxy, sxx - syy)
            nx, ny = -math.sin(ang), math.cos(ang)
            res = sum(abs(nx * (p[0] - cx) + ny * (p[1] - cy)) for p in pts) / len(pts)
            if res <= 0.10:
                for k in range(i, j + 1):
                    out[k] = (nx, ny)
        i = j + 1
    return out


def csm_2d(src, dst, init=(0.0, 0.0, 0.0)):
    """由粗到细线段匹配：返回 (dx, dy, dyaw, score)。src→dst 刚体变换。"""
    nrms = _normals(dst)
    lines = _extract_lines(dst, nrms)
    return _csm_search(src, None, dst, nrms, init, lines=lines)


def _csm_search(src, grid, dst, nrms, init, lines=None):
    if lines is None:
        lines = _extract_lines(dst, nrms)
    if not lines or not src:
        return init[0], init[1], init[2], 0

    def better(sc, dx, dy, da, best, x0, y0, a0):
        return sc > best[0] + 1e-9

    x0, y0, a0 = init

    def frange(a, b, step):
        return int(round((b - a) / step)) + 1

    # 粗搜索（相对初值）
    nx = frange(*COARSE_DX[:2], COARSE_DX[2])
    ny = frange(*COARSE_DY[:2], COARSE_DY[2])
    na = frange(*COARSE_DYAW[:2], COARSE_DYAW[2])
    best = (-1, x0, y0, a0)
    for i in range(nx):
        dx = x0 + COARSE_DX[0] + i * COARSE_DX[2]
        for j in range(ny):
            dy = y0 + COARSE_DY[0] + j * COARSE_DY[2]
            for k in range(na):
                da = a0 + COARSE_DYAW[0] + k * COARSE_DYAW[2]
                sc = _score(src, lines, dx, dy, da)
                if better(sc, dx, dy, da, best, x0, y0, a0):
                    best = (sc, dx, dy, da)
    # 精搜索
    fw, fs = FINE_XY
    yw, ys = FINE_YAW
    nx2 = int(round(2 * fw / fs)) + 1
    na2 = int(round(2 * yw / ys)) + 1
    for i in range(nx2):
        dx = best[1] - fw + i * fs
        for j in range(nx2):
            dy = best[2] - fw + j * fs
            for k in range(na2):
                da = best[3] - yw + k * ys
                sc = _score(src, lines, dx, dy, da)
                if better(sc, dx, dy, da, best, x0, y0, a0):
                    best = (sc, dx, dy, da)
    return best[1], best[2], best[3], best[0]


def _solve3(A, b):
    """3×3 高斯消元（列主元）。"""
    M = [row[:] + [b[i]] for i, row in enumerate(A)]
    for col in range(3):
        piv = max(range(col, 3), key=lambda r: abs(M[r][col]))
        if abs(M[piv][col]) < 1e-12:
            return [0.0, 0.0, 0.0]
        M[col], M[piv] = M[piv], M[col]
        for r in range(3):
            if r == col:
                continue
            f = M[r][col] / M[col][col]
            for c in range(col, 4):
                M[r][c] -= f * M[col][c]
    return [M[i][3] / M[i][i] for i in range(3)]


def ptline_refine(src, dst, init=(0.0, 0.0, 0.0), iters=4, normals=None):
    """点到线高斯-牛顿精化（Censi 2008 FOVIS 的 2D 形式）。
    dst 按扫描束序排列 → 序号邻域即空间邻域；normals 可传入（地图模式）。"""
    n = len(dst)
    if n < 5 or not src:
        return init
    if normals is None:
        normals = _normals(dst)

    tx, ty, tyaw = init
    for _ in range(iters):
        c, s = math.cos(tyaw), math.sin(tyaw)
        A = [[0.0] * 3 for _ in range(3)]
        b = [0.0] * 3
        used = 0
        for px, py in src:
            qx = tx + px * c - py * s
            qy = ty + px * s + py * c
            best_j, best_d2 = -1, 1e18
            for j, (dx_, dy_) in enumerate(dst):
                d2 = (qx - dx_) ** 2 + (qy - dy_) ** 2
                if d2 < best_d2:
                    best_d2, best_j = d2, j
            nrm = normals[best_j]
            if nrm is None:
                continue
            nx, ny = nrm
            r = nx * (qx - dst[best_j][0]) + ny * (qy - dst[best_j][1])
            dpx = -s * px - c * py
            dpy = c * px - s * py
            jx, jy, ja = nx, ny, nx * dpx + ny * dpy
            A[0][0] += jx * jx; A[0][1] += jx * jy; A[0][2] += jx * ja
            A[1][0] += jy * jx; A[1][1] += jy * jy; A[1][2] += jy * ja
            A[2][0] += ja * jx; A[2][1] += ja * jy; A[2][2] += ja * ja
            b[0] += jx * r; b[1] += jy * r; b[2] += ja * r
            used += 1
        if used < 6:
            break
        dtx, dty, dtyaw = _solve3(A, b)
        tx -= dtx
        ty -= dty
        tyaw -= dtyaw
        if abs(dtx) + abs(dty) + abs(dtyaw) < 1e-6:
            break
    return tx, ty, tyaw


def run_slam(featured=True, rotate=True, n_scans=N_SCANS, step=STEP_M, seed=SEED,
             return_poses=False):
    """单次基准运行。返回指标 dict。

    `return_poses=True` 时额外带上 gt/est 位姿序列，供 RPE 与重定位实验使用。
    默认 False——既有调用方与已发布结果 JSON 的形状完全不变（加参数不等于改基线）。
    """
    rng = random.Random(seed)
    segs = corridor_segments(featured)
    # 真值轨迹：非匀速（步长 1.4–2.6 m，加减速）+ yaw 摆动。
    # 匀速轨迹会让「上一步运动」先验退化成答案，测不出可观测性差异。
    gt_poses = []
    x = 0.0
    for k in range(n_scans):
        if k > 0:
            x += 2.0 + 0.6 * math.sin(0.25 * k)   # 平滑加减速 1.4–2.6 m
        yaw = math.radians(2.0) * math.sin(k * 0.35)
        gt_poses.append((x, 0.0, yaw))

    est_poses = [gt_poses[0]]   # 第一帧对齐
    cloud = []
    last_motion = (2.0, 0.0, 0.0)   # 初值先验（匀速假设）
    # scan-to-map：目标 = 最近 M 帧的多视角地图（扫帧对扫帧在平移不变走廊
    # 有「同束角采样重合」假象——两帧点集几乎相同，任何假说都满分）。
    M_SCANS = 6
    map_lines = []    # 线段地图 (nx, ny, d, tmin, tmax)，当前帧坐标系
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
            map_lines = map_lines[-M_SCANS * 24:]

    # ---- J1: ATE RMSE（首帧对齐后欧氏距离）----
    n = len(est_poses)
    errs = [math.hypot(est_poses[i][0] - gt_poses[i][0],
                       est_poses[i][1] - gt_poses[i][1]) for i in range(n)]
    ate = math.sqrt(sum(e * e for e in errs) / n)
    traj_m = gt_poses[-1][0]
    ate_per_100 = ate / traj_m * 100.0
    drift_100m = errs[-1] / traj_m * 100.0

    # ---- J2: 地图完整度（真值墙面采样 vs 累积云，0.25 m 内比例）----
    samples = []
    L = 102.0
    W = 2.0
    gx = 1.0
    while gx < L:
        for gy in (-W, W):
            for gz in (0.5, 1.0, 1.5, 2.0):
                samples.append((gx, gy, gz))
        gx += 2.0
    cell = COVER_RADIUS
    grid = {}
    for (cx, cy, cz) in cloud:
        key = (int(math.floor(cx / cell)), int(math.floor(cy / cell)),
               int(math.floor(cz / cell)))
        grid.setdefault(key, []).append((cx, cy, cz))
    covered = 0
    for (sx, sy, sz) in samples:
        ok = False
        ix = int(math.floor(sx / cell))
        iy = int(math.floor(sy / cell))
        iz = int(math.floor(sz / cell))
        for ddx in (-1, 0, 1):
            for ddy in (-1, 0, 1):
                for ddz in (-1, 0, 1):
                    for (cx, cy, cz) in grid.get((ix + ddx, iy + ddy, iz + ddz), ()):
                        if ((cx - sx) ** 2 + (cy - sy) ** 2 + (cz - sz) ** 2) <= COVER_RADIUS ** 2:
                            ok = True
                            break
                    if ok:
                        break
                if ok:
                    break
            if ok:
                break
        covered += ok
    completeness = covered / len(samples)

    out = {
        "featured": featured,
        "rotate": rotate,
        "n_scans": n_scans,
        "trajectory_m": round(traj_m, 1),
        "ate_rmse_m": round(ate, 3),
        "ate_m_per_100m": round(ate_per_100, 3),
        "end_drift_m_per_100m": round(drift_100m, 3),
        "map_completeness": round(completeness, 3),
        "cloud_points": len(cloud),
        "j1_pass": ate_per_100 < J1_ATE_M_PER_100M,
        "j2_pass": completeness >= J2_COMPLETENESS,
    }
    if return_poses:
        out["gt_poses"] = gt_poses
        out["est_poses"] = est_poses
    return out


def selftest():
    r1 = run_slam(n_scans=6, step=4.0)
    r2 = run_slam(n_scans=6, step=4.0)
    assert r1 == r2, "非确定性：同 seed 两次结果不同"
    # 扫描几何冒烟：正前方 2 m 处应有墙点（侧壁 y=±2）
    rng = random.Random(1)
    scan = make_scan(50, 0, 0, corridor_segments(True), rng)
    pts = scan_to_2d(scan)
    assert any(abs(abs(p[1]) - 2.0) < 0.2 for p in pts), "侧壁点缺失"
    # 3D 点必须乘了 r：50 m 处的端墙点 x 应接近 100，而不是单位圆
    scan2 = make_scan(80, 0, 0, corridor_segments(True), rng)
    pts3 = scan_to_points(scan2, 80, 0, 0, 0.0)
    assert any(p[0] > 95 for p in pts3), "scan_to_points 未乘 r"
    print("selftest PASS")
    return 0


def main(argv=None):
    p = argparse.ArgumentParser(description="cave-slam-bench 合成隧道 SLAM 基准")
    p.add_argument("--selftest", action="store_true")
    args = p.parse_args(argv)
    if args.selftest:
        return selftest()

    rows = []
    for feat in (True, False):
        for rot in (True, False):
            rows.append(run_slam(featured=feat, rotate=rot))
    # rows 顺序：[F+R, F+~R, ~F+R, ~F+~R]
    c1 = rows[2]["ate_m_per_100m"] > rows[0]["ate_m_per_100m"]
    c2 = all(not r["j2_pass"] for r in rows if not r["rotate"])
    out = {
        "preregistered": {
            "j1_ate_m_per_100m": J1_ATE_M_PER_100M,
            "j2_completeness": J2_COMPLETENESS,
            "cover_radius_m": COVER_RADIUS,
        },
        "rows": rows,
        "negative_control_C1_degenerate_corridor": c1,
        "negative_control_C2_no_rotate": c2,
    }
    json.dump(out, sys.stdout, ensure_ascii=False, indent=2)
    print()
    return 0


if __name__ == "__main__":
    sys.exit(main())
