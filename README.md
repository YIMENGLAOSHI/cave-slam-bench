# cave-slam-bench

> [!NOTE]
> **📌 仓库状态** · 🟢 活跃 · `Python` · 最近推送 2026-12-24 · 提交历史见 [commits](https://github.com/YIMENGLAOSHI/cave-slam-bench/commits/main) · **research-os 方法与执行线**
> 🏠 [账户主页](https://github.com/YIMENGLAOSHI) ｜ 🗂 [全目录 garden-index](https://github.com/YIMENGLAOSHI/garden-index) ｜ 📜 [运营登记 garden-registry](https://github.com/YIMENGLAOSHI/garden-registry)

**地下 2D LiDAR SLAM 基准（合成隧道版）** · scouting 03 执行仓 · G2 集成缺口

零第三方依赖、seed 固定逐位可复现的合成隧道基准，量化两件事：
1. 2D LiDAR + 俯仰旋转累积 3D 的地图完整度（禁旋转 = 负对照）；
2. 扫描匹配里程计在「有特征走廊」vs「无特征长走廊」的漂移（退化 = 负对照）。

## 结果摘要（详见 [`docs/RESULTS.md`](docs/RESULTS.md)）

| 格子 | ATE/100 m | 完整度 | J1 (<0.5) | J2 (≥0.5) |
|---|---:|---:|:--:|:--:|
| 有特征 · 旋转 | **3.98** | 0.730 | ❌ | ✅ |
| 有特征 · 禁旋转 | 3.98 | 0.243 | ❌ | ❌ |
| 无特征 · 旋转 | **48.33** | 0.775 | ❌ | ✅ |
| 无特征 · 禁旋转 | 48.33 | 0.250 | ❌ | ❌ |

- **C1 成立**：特征走廊 12.1× 优于退化走廊
- **C2 成立**：旋转累积把完整度从 0.24 提到 0.73
- **J1 否定**：最小 CSM 里程计（无位姿图/回环）达不到 0.5 m/100 m——生产级需完整 SLAM 栈

## 预注册判据（跑之前定死，阈值未动）

- **J1 轨迹**：ATE RMSE < 0.5 m / 100 m（Sturm 2012 TUM 口径）
- **J2 地图**：完整度 ≥ 0.5（0.25 m 覆盖半径）
- **C1**：无特征走廊 ATE 必须显著更差
- **C2**：禁旋转 J2 必须 < 0.5

## 方法（教科书标准件）

射线-线段扫描 → 断点分割 + 分段 PCA（Diosi & Kleeman 2005）→ 线段地图
scan-to-map（Olson 2009 CSM 线段变体）→ 由粗到细搜索 + 速度先验。

## 复现

```bash
python tools/slam_bench.py --selftest   # 自检
python tools/slam_bench.py > docs/slam_results.json
python -m unittest discover tests -v    # 8 项测试
python tools/_diag5.py                  # 逐步诊断
```

## 目录

| 路径 | 内容 |
|---|---|
| `tools/slam_bench.py` | 基准主程序（合成隧道 + 匹配里程计 + J1/J2/C1/C2） |
| `docs/RESULTS.md` | 结果、调参史（12 条假象修复）、剩余失败模式 |
| `docs/slam_results.json` | 四格原始数据 |
| `external/` | 真机外协五件套（预注册/数据模板/分析/预算/方法） |
| `tests/test_sim.py` | 单元测试 |

## 对真机外协的含义

- J1 需要**带回环的完整 SLAM 栈**，不能只带扫帧匹配
- 旋转累积有效 → 云台俯仰扫描值得做
- 无特征长巷必须额外传感（轮速计/IMU/绳编码器）


## 接 VehicleIR 观测契约（实施方案 §5.1 第 4 条）

| 文件 | 作用 |
|---|---|
| `vehicleir_export.py` | 基准结果行 → VehicleIR `vehicle_observation` v0.3 消息 |
| `datasets.json` | 四类场景数据集登记（版本/许可/缺口）+ 七项必备指标状态 |
| `tests/test_vehicleir_export.py` | 协方差诚实性等 8 项回归锁 |
| `tests/test_dataset_registry.py` | 登记表纪律 6 项（缺项必须显式 MISSING，状态词合法） |
| `tools/slam_metrics.py` + `tests/test_slam_metrics.py` | 四项补齐指标 + 12 项协议锁（含 4 条变异对照） |

两条硬性纪律，都有测试钉住：

1. **协方差由实测误差推得，绝不填零。** `σ² = ATE_rmse²`；`ate_rmse_m` 缺失/为 0/
   判据未跑 → `ExportRefused`。零协方差等于声称完全精确，VehicleIR 观测门禁会直接拒收，
   所以本仓在导出侧就先拒绝，而不是把脏数据推给下游。
2. **预注册判据不过 → health 降级。** J1（ATE 阈值）当前实测 **3.98 vs 预注册 0.5 → 未通过**，
   因此导出的消息一律 `health.status = degraded`：有输出不等于可用。

耦合方式只走契约名/版本（`vehicle-universal-ir/contract-card` + `observation v0.3`），
不 import 对方模块路径——测试里有一条专门断言这一点。

**指标补齐（2026-12-26）**：`tools/slam_metrics.py` 把原先标 MISSING 的四项变成实测值，
工件在 `artifacts/metrics_extended.json`，登记表逐项写清**协议限制**（不写裸 PRODUCED）：

| 指标 | 实测 | 限制（写进登记表，不许省略） |
|---|---|---|
| RPE | 0.3951 m / 0.1949°（49 段对，1 m 段） | SE(2) 相对位姿误差，非逐帧差分 |
| 配准吸引域成功率 | 0.70（28/40） | **不是全局重定位**——无先验候选搜索未实现，不得引用为重定位能力 |
| 运行时间 | 70.3 s @ n_scans=50 | 本机单线程固定种子，非跨机可比 |
| 内存峰值 | 1234.3 KiB | 在 n_scans=12 缩减配置下测（tracemalloc 自身 3~5 倍开销），与上一行不同配置不可并列 |

顺带挖出一个不能藏的结论：**满配 6 个种子里 1 个发散（0.1667），而已发布基线用的默认种子
3.98 m/100m 恰好是这 6 个里最好的一个**（其余 5.12 / 6.20 / 6.39 / 16.53 / 17.89 / 34.89）。
所以单种子基线偏乐观；n=6 的二项区间很宽，只能说"基线不具代表性"，不是产品失效率。
另外踩过一个坑并写进登记表：缩短轨迹测失败率是无效的——`ate_m_per_100m` 按 100 m 归一化，
`n_scans=12` 时同一 seed 从 3.98 变 29.7，那测的是归一化而不是鲁棒性。

**剩余缺口**：
真实隧道 / 城市道路 / 地下停车场三类数据未获得，故"融合优于单 LiDAR"之类说法在本仓无依据。
