# -*- coding: utf-8 -*-
"""slam_metrics 回归锁。

这里锁的不是"数值好看"，而是**协议不被悄悄改掉**：
RPE 的 SE(2) 数学、失败率必须满配、吸引域测试不得冒充全局重定位、
登记表引用的数字必须与实测工件一致。
"""
import io
import json
import math
import os
import sys
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "tools"))

import slam_metrics as M      # noqa: E402
import slam_bench as B        # noqa: E402


def _load_json(*parts):
    with io.open(os.path.join(ROOT, *parts), encoding='utf-8') as fh:
        return json.loads(fh.read())


def _pose_close(a, b, eps=1e-9):
    return (abs(a[0] - b[0]) < eps and abs(a[1] - b[1]) < eps
            and abs(math.sin(a[2] - b[2])) < eps and abs(math.cos(a[2] - b[2]) - 1) < eps)


class TestRpeMath(unittest.TestCase):
    def test_identity_pose_roundtrip(self):
        for p in [(0.0, 0.0, 0.0), (3.0, -2.0, 0.7), (-1.5, 4.25, -2.2)]:
            self.assertTrue(_pose_close(M._mul(p, M._inv(p)), (0.0, 0.0, 0.0)), p)

    def test_zero_when_estimated_equals_ground_truth(self):
        gt = [(2.0 * k, 0.0, math.radians(3.0 * math.sin(k))) for k in range(30)]
        tr, rr, n = M.rpe(gt, list(gt), seg_m=1.0)
        self.assertGreater(n, 0)
        self.assertAlmostEqual(0.0, tr, places=9)
        self.assertAlmostEqual(0.0, rr, places=9)

    def test_detects_constant_scale_error(self):
        """估计轨迹每步多走 10% → RPE 必须报出来，不能因为 ATE 小而漏掉。"""
        gt = [(2.0 * k, 0.0, 0.0) for k in range(30)]
        est = [(2.2 * k, 0.0, 0.0) for k in range(30)]
        tr, rr, n = M.rpe(gt, est, seg_m=1.0)
        self.assertGreater(tr, 0.15, (tr, rr, n))

    def test_returns_none_when_segment_unreachable(self):
        tr, rr, n = M.rpe([(0.0, 0.0, 0.0), (0.1, 0.0, 0.0)],
                          [(0.0, 0.0, 0.0), (0.1, 0.0, 0.0)], seg_m=1.0)
        self.assertEqual((None, None, 0), (tr, rr, n))


class TestProtocolLocks(unittest.TestCase):
    def test_failure_rate_must_use_full_trajectory(self):
        """缩轨迹测失败率 = 测归一化。有人图快改默认值必须被这条咬住。"""
        sig = __import__("inspect").signature(M.sweep)
        self.assertIsNone(sig.parameters["n_scans"].default,
                          "sweep 的 n_scans 默认必须是 None→满配，不得写死缩减值")
        self.assertEqual(B.N_SCANS, 50)

    def test_divergence_threshold_is_predeclared_constant(self):
        self.assertTrue(isinstance(M.DIVERGENCE_ATE_M_PER_100M, float))
        self.assertGreater(M.DIVERGENCE_ATE_M_PER_100M, 0.0)

    def test_reloc_test_declares_itself_as_basin_not_global(self):
        """吸引域结论不得被包装成"会重定位"。

        同时锁源码与工件：只查工件的话，别人把源码里的声明删掉、复用旧 JSON 就检不出来。
        """
        art = _load_json("artifacts", "metrics_extended.json")
        rl = art["relocalization"]
        self.assertIn("非全局重定位", rl["protocol_note"])
        with io.open(os.path.join(ROOT, "tools", "slam_metrics.py"),
                     encoding="utf-8") as fh:
            src = fh.read()
        self.assertIn('"protocol_note": "配准吸引域测试，非全局重定位', src.replace("\r\n", "\n"),
                      "源码里的限制声明被删了——工件与代码必须同时说明这不是全局重定位")
        self.assertNotIn("relocalization_success_rate", rl,
                         "键名应带 basin，避免被当成重定位能力引用")
        self.assertTrue(0.0 <= rl["reloc_basin_success_rate"] <= 1.0)

    def test_memory_measured_separately_from_runtime(self):
        art = _load_json("artifacts", "metrics_extended.json")
        self.assertNotEqual(art["memory"]["n_scans"], art["single_run"]["n_scans"])
        self.assertGreater(art["memory"]["runtime_ms_traced"],
                           art["single_run"]["runtime_ms"] / float(
                               art["single_run"]["n_scans"]) * art["memory"]["n_scans"])

    def test_run_slam_baseline_shape_unchanged(self):
        """加 return_poses 不得改变默认返回键集合（否则已发布结果对不上）。"""
        r = B.run_slam(n_scans=2, step=4.0)
        self.assertNotIn("gt_poses", r)
        r2 = B.run_slam(n_scans=2, step=4.0, return_poses=True)
        self.assertEqual(sorted(r), sorted(k for k in r2 if k not in ("gt_poses", "est_poses")))


class TestRegistryMatchesArtifact(unittest.TestCase):
    """登记表里的每个数字都必须能在实测工件里找到——防止文实漂移。"""

    @classmethod
    def setUpClass(cls):
        cls.reg = _load_json("datasets.json")["required_metrics"]
        cls.art = _load_json("artifacts", "metrics_extended.json")

    def test_no_metric_left_missing(self):
        left = [k for k, v in self.reg.items() if not k.startswith("$")
                and str(v).startswith("MISSING")]
        self.assertEqual([], left, "仍有未生产指标: %s" % left)

    def test_quoted_numbers_exist_in_artifact(self):
        sr, rl, ms = self.art["single_run"], self.art["relocalization"], self.art["multi_seed"]
        self.assertIn("%.4f" % sr["rpe_1m_trans_m"], self.reg["rpe_deg"])
        self.assertIn("%.4f" % sr["rpe_1m_rot_deg"], self.reg["rpe_deg"])
        self.assertIn("%.2f" % rl["reloc_basin_success_rate"],
                      self.reg["relocalization_success_rate"])
        self.assertIn("%.0f" % sr["runtime_ms"], self.reg["runtime_ms"])
        self.assertIn("%.1f" % self.art["memory"]["peak_heap_kib"], self.reg["peak_memory"])
        self.assertIn("%.4f" % ms["failure_rate"], self.reg["failure_rate"])

    def test_failure_rate_reports_small_sample_caveat(self):
        """n=6 就说"不代表产品失效率"，不许写成结论性失效率。"""
        self.assertIn("置信区间", self.reg["failure_rate"])
        self.assertIn(str(self.art["multi_seed"]["n_runs"]), self.reg["failure_rate"])


if __name__ == "__main__":
    unittest.main()
