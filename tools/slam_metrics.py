#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""slam_metrics.py — 补齐基准此前"未测量"的四项指标。

对应外部审阅 §5.1 第 2 条要求的指标清单。之前 `datasets.json` 里
RPE / 重定位成功率 / 运行时间 / 内存峰值 / 失败率 都标着 MISSING——
本模块把它们变成真数，然后登记表才允许改成 PRODUCED。

诚实边界（很重要，别把这里的数字当成"能重定位了"）：
  · **重定位协议测的是配准吸引域**：从真值加一个已知扰动出发，能否收敛回真值附近。
    它是全局重定位的**必要条件而不是充分条件**——真实重定位还要处理
    无先验的候选搜索（描述子/分支定界），本仓没有实现那一层，所以指标名叫
    `reloc_basin_success_rate` 而不是 `relocalization_success_rate`。
  · 运行时间/内存是本机单线程、固定种子的**参考值**，不是跨机可比的硬指标，
    报告里必须带 Python 版本与机器指纹（本模块输出含 python 版本）。
  · 失败率的判据（发散发数）是**预声明**的常量，不许跑完再回头调。
"""
from __future__ import annotations
import io
import math
import random
import sys
import time
import tracemalloc

try:
    import slam_bench as B
except ImportError:                      # 允许从仓根直接跑
    sys.path.insert(0, "tools")
    import slam_bench as B

DIVERGENCE_ATE_M_PER_100M = 20.0     # 预声明：超过即判该次运行失败
RELOC_POS_TOL_M = 0.5                # 吸引域判定：位置误差阈值
RELOC_YAW_TOL_DEG = 5.0


def _inv(p):
    x, y, t = p
    c, s = math.cos(t), math.sin(t)
    return (-c * x - s * y, s * x - c * y, -t)


def _mul(a, b):
    ax, ay, at = a
    bx, by, bt = b
    c, s = math.cos(at), math.sin(at)
    return (ax + c * bx - s * by, ay + s * bx + c * by, at + bt)


def rpe(gt, est, seg_m=1.0):
    """相对位姿误差：按 gt 弧长切 ~seg_m 的段，比较段内相对运动。

    返回 (trans_rmse_m, rot_rmse_deg, n_pairs)。
    """
    rel_g, rel_e = [], []
    acc = 0.0
    anchor_g = anchor_e = 0
    for i in range(1, len(gt)):
        d = math.hypot(gt[i][0] - gt[i - 1][0], gt[i][1] - gt[i - 1][1])
        acc += d
        if acc >= seg_m:
            g = _mul(_inv(gt[anchor_g]), gt[i])
            e = _mul(_inv(est[anchor_e]), est[i])
            rel_g.append(g)
            rel_e.append(e)
            anchor_g = anchor_e = i
            acc = 0.0
    if not rel_g:
        return None, None, 0
    te = [math.hypot(g[0] - e[0], g[1] - e[1]) for g, e in zip(rel_g, rel_e)]
    re = [abs(math.degrees(math.atan2(math.sin(g[2] - e[2]), math.cos(g[2] - e[2]))))
          for g, e in zip(rel_g, rel_e)]
    return (round(math.sqrt(sum(v * v for v in te) / len(te)), 4),
            round(math.sqrt(sum(v * v for v in re) / len(re)), 4),
            len(te))


def reloc_basin(n_trials=40, seed=20261226, featured=True):
    """从真值加随机扰动出发，测配准能否收敛回真值附近。"""
    rng = random.Random(seed)
    segs = B.corridor_segments(featured)
    ok = 0
    errs = []
    for k in range(n_trials):
        x = 6.0 + rng.uniform(0.0, 30.0)
        yaw = math.radians(rng.uniform(-3.0, 3.0))
        src = B.make_scan(x, 0.0, yaw, segs, rng)
        dst = B.make_scan(x, 0.0, 0.0, segs, rng)          # 参考帧（车体系）
        init = (rng.uniform(-1.2, 1.2), rng.uniform(-0.8, 0.8),
                math.radians(rng.uniform(-8.0, 8.0)))
        dx, dy, dyaw, score = B.csm_2d(B.scan_to_2d(src), B.scan_to_2d(dst), init=init)
        # 真值相对变换约为 (0,0,-yaw)：以水平/航向残差判定收敛
        err_pos = math.hypot(dx - 0.0, dy - 0.0)
        err_yaw = abs(math.degrees(dyaw - (-yaw)))
        errs.append((round(err_pos, 3), round(err_yaw, 2)))
        if err_pos <= RELOC_POS_TOL_M and err_yaw <= RELOC_YAW_TOL_DEG:
            ok += 1
    return {"trials": n_trials, "success": ok,
            "reloc_basin_success_rate": round(ok / n_trials, 4),
            "median_pos_err_m": round(sorted(e[0] for e in errs)[len(errs) // 2], 3),
            "median_yaw_err_deg": round(sorted(e[1] for e in errs)[len(errs) // 2], 2),
            "protocol_note": "配准吸引域测试，非全局重定位（无候选搜索层）"}


def timed_run(trace_memory=False, **kw):
    """带运行时间（可选内存峰值）的单次基准。

    `tracemalloc` 在这类重 Python 循环上有 3~5 倍开销（实测把 70 s 拖到 300 s+），
    因此默认不开；需要内存峰值时**单独跑一次缩减配置**并标注配置，
    绝不把"开了追踪的运行时间"和"没开的"混在同一列里。
    """
    if trace_memory:
        tracemalloc.start()
    t0 = time.perf_counter()
    r = B.run_slam(return_poses=True, **kw)
    dt = time.perf_counter() - t0
    peak = None
    if trace_memory:
        _, peak = tracemalloc.get_traced_memory()
        tracemalloc.stop()
    tr, rr, n = rpe(r["gt_poses"], r["est_poses"])
    r.update({"runtime_ms": round(dt * 1000.0, 1),
              "peak_heap_kib": (round(peak / 1024.0, 1) if peak is not None else None),
              "memory_traced": bool(trace_memory),
              "rpe_1m_trans_m": tr, "rpe_1m_rot_deg": rr, "rpe_pairs": n})
    return r


def sweep(n=3, base_seed=20261226, n_scans=None):
    """多种子扫描：失败率与指标分布。**必须用满配轨迹**。

    踩过的坑（写在这里防止被"调参"掉）：先用 n_scans=12 缩减配置跑，seed 20261226
    得 29.7 m/100m 判为发散，同一 seed 满配却是 3.98。原因不是算法崩了，而是
    `ate_m_per_100m` 按 100 m 归一化——轨迹缩到 ~24 m 时初帧对齐残差被除以很短的
    路程，数值必然爆。也就是说**缩短轨迹测出来的"失败率"测的是归一化，不是鲁棒性**。
    所以失败率一律满配（约 70 s/次）；换配置得到的数字不可与本列并列。
    """
    if n_scans is None:
        n_scans = B.N_SCANS
    fails, runs = 0, []
    for i in range(n):
        r = timed_run(seed=base_seed + i, n_scans=n_scans)
        bad = (r["ate_m_per_100m"] > DIVERGENCE_ATE_M_PER_100M
               or any(v != v for v in (r["ate_rmse_m"], r["map_completeness"])))
        fails += 1 if bad else 0
        runs.append({"seed": base_seed + i, "n_scans": n_scans,
                     "ate_m_per_100m": r["ate_m_per_100m"],
                     "rpe_1m_trans_m": r["rpe_1m_trans_m"],
                     "runtime_ms": r["runtime_ms"], "failed": bad})
    return {"n_runs": n, "protocol": {"n_scans": n_scans, "full_config_n_scans": B.N_SCANS},
            "normalization_warning": "ate_m_per_100m 按 100 m 归一化：缩短 n_scans 会人为放大该值"
                                     "（实测 n_scans=12 时同一 seed 从 3.98 变 29.7），"
                                     "故失败率只在满配下测",
            "failures": fails,
            "failure_rate": round(fails / n, 4),
            "divergence_threshold_m_per_100m": DIVERGENCE_ATE_M_PER_100M,
            "runs": runs}


def main():
    import json
    import os
    out = os.environ.get("SLAM_METRICS_OUT")
    if out and os.path.exists(out):
        try:
            d = json.loads(io.open(out, encoding="utf-8", errors="strict").read())
            _report(d)
            return d
        except (UnicodeDecodeError, ValueError):
            pass                       # 上次被 shell 写坏，重算
    one = timed_run()                                  # 满配，不追踪内存
    mem = timed_run(trace_memory=True, n_scans=12)     # 内存峰值单独测
    rel = reloc_basin()
    sw = sweep()
    d = {"scope": "SIMULATED_SYNTHETIC_TUNNEL — 合成隧道，非真实隧道数据",
         "python": sys.version.split()[0],
         "single_run": {k: one[k] for k in ("featured", "rotate", "n_scans",
                                            "trajectory_m", "ate_rmse_m", "ate_m_per_100m",
                                            "end_drift_m_per_100m", "map_completeness",
                                            "rpe_1m_trans_m", "rpe_1m_rot_deg", "rpe_pairs",
                                            "runtime_ms", "j1_pass", "j2_pass")},
         "memory": {"n_scans": mem["n_scans"], "peak_heap_kib": mem["peak_heap_kib"],
                    "runtime_ms_traced": mem["runtime_ms"],
                    "note": "tracemalloc 有 3~5 倍开销，故单独用缩减配置测，"
                            "不与 single_run.runtime_ms 混用"},
         "relocalization": rel,
         "multi_seed": sw}
    if out:
        io.open(out, "w", encoding="utf-8").write(json.dumps(d, ensure_ascii=False, indent=1))
    _report(d)
    return d


def _report(d):
    import json
    sr = d["single_run"]
    print(json.dumps(sr, ensure_ascii=False))
    print(json.dumps(d["memory"], ensure_ascii=False))
    print(json.dumps(d["relocalization"], ensure_ascii=False))
    ms = d["multi_seed"]
    print("multi_seed n=%s failures=%s rate=%s" % (ms["n_runs"], ms["failures"],
                                                    ms["failure_rate"]))


if __name__ == "__main__":
    main()
