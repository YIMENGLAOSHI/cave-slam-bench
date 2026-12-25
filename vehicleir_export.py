#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""vehicleir_export.py — 把 SLAM 基准结果导出为 VehicleIR 观测消息。

对应《智能驾驶仓库分析与实施方案 v0.3》§5.1 第 4 条：
"将 SLAM 结果输出为带协方差、坐标系和健康标志的定位消息，接入 observation schema"。

耦合纪律：只按 VehicleIR 发布的**契约名/版本号**对齐
（`vehicle-universal-ir/contract-card`，schemas: observation v0.3），
不引用对方仓内模块路径——那样两边一起烂。

诚实纪律（本模块存在的主要理由）：
  · 协方差必须由实测误差推得，**绝不填零**。零协方差＝声称完全精确，
    在 VehicleIR 观测门禁里属于 OBS7 直接拒绝的对象；
  · 基准未通过预注册判据时，health 必须降级，不得因为"有输出"就报 ok；
  · 缺少误差统计时宁可拒绝导出（`unknown` 不是可下发的观测）。
"""
from __future__ import annotations

CONTRACT = "vehicle-universal-ir/contract-card"
SCHEMA_VERSION = "0.3"
MESSAGE_TYPE = "vehicle_observation"


class ExportRefused(ValueError):
    """证据不足，不允许伪造一条看起来合法的观测。"""


def export_row(row, *, sequence, source_id="slam_lidar", clock_domain="sim_clock",
               frame_id="map", timestamp_ns, pose_xy_m, heading_rad=None,
               runtime_ms=None, peak_rss_kib=None):
    """results 行 → observation 消息。

    协方差取自 `ate_rmse_m`（米级绝对轨迹误差）：σ² = ATE_rmse²。
    ATE 缺失/非正 → 拒绝（不允许默认成 0，那等于谎报精度）。
    """
    ate = row.get("ate_rmse_m")
    if not isinstance(ate, (int, float)) or ate <= 0:
        raise ExportRefused("缺 ate_rmse_m 或非正（%r）——无误差证据不得声称已知协方差" % (ate,))
    if not isinstance(sequence, int) or sequence < 0:
        raise ExportRefused("sequence 必须为非负整数")

    # J1（预注册的 ATE 阈值）不过 → 定位质量不足以进快车道，健康降级
    if row.get("j1_pass") is True:
        health = "ok"
    elif row.get("j1_pass") is False:
        health = "degraded"
    else:
        raise ExportRefused("j1_pass 未知——未跑判据不得导出")

    sigma2 = float(ate) ** 2
    state = {"x_m": float(pose_xy_m[0]), "y_m": float(pose_xy_m[1])}
    if heading_rad is not None:
        state["yaw_rad"] = float(heading_rad)

    return {
        "schema_version": SCHEMA_VERSION,
        "message_type": MESSAGE_TYPE,
        "timestamp_ns": int(timestamp_ns),
        "clock_domain": clock_domain,
        "frame_id": frame_id,
        "sequence": int(sequence),
        "source_id": source_id,
        "state": state,
        "uncertainty": {
            "status": "known",
            # 各向同性近似：σ² = ATE_rmse²。这是**保守简化**，
            # 真实对角协方差需按轴向分解后替换（已在 docs 记为待办）。
            "covariance": [sigma2, sigma2],
            "description": "isotropic approximation from benchmark ATE_rmse (m)",
        },
        "health": {"status": health,
                   "diagnostics": ["j1_ate_pass=%s" % row.get("j1_pass"),
                                   "ate_m_per_100m=%s" % row.get("ate_m_per_100m")]},
        "provenance": {
            "contract": CONTRACT,
            "benchmark": "cave-slam-bench synthetic tunnel",
            "dataset": row.get("dataset", "synthetic_tunnel_v1"),
            "license_status": row.get("license_status", "UNKNOWN"),
            "runtime_ms": runtime_ms,
            "peak_rss_kib": peak_rss_kib,
        },
    }


def self_check(msg):
    """导出后本地再跑一遍 VehicleIR 门禁的核心不变式（不依赖对方仓）。"""
    problems = []
    if msg["schema_version"] != SCHEMA_VERSION:
        problems.append("schema_version")
    cov = msg["uncertainty"]["covariance"]
    if not cov or any(c <= 0 for c in cov):
        problems.append("covariance must be positive and present")
    if msg["uncertainty"]["status"] != "known":
        problems.append("uncertainty.status")
    if msg["health"]["status"] not in ("ok", "degraded"):
        problems.append("health.status")
    if not msg["frame_id"] or not msg["clock_domain"]:
        problems.append("frame/clock must be explicit")
    return problems
