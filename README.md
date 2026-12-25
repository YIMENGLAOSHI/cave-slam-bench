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
