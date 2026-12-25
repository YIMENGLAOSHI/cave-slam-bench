# -*- coding: utf-8 -*-
"""test_dataset_registry.py — 数据集/指标登记的诚实性校验。

不是查格式，是查**有没有把没做的东西说成做了**：
  · 四类场景必须都在册（合成隧道 / 真实隧道 / 城市道路 / 地下停车场）；
  · 未获得的数据集必须写 UNKNOWN + blocking_gap，禁止留空（留空会被下游当成"没这项要求"）；
  · 七项必备指标逐项标 PRODUCED / MISSING / PARTIAL，MISSING 不得静默省略。
"""
import json
import os
import unittest

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REG = json.load(open(os.path.join(HERE, "datasets.json"), encoding="utf-8"))
KINDS = {"synthetic_tunnel", "real_tunnel", "urban_road", "underground_parking"}
REQUIRED_METRICS = {"ate_m", "rpe_deg", "drift_per_100m", "relocalization_success_rate",
                    "runtime_ms", "peak_memory", "failure_rate"}


class TestRegistry(unittest.TestCase):

    def test_all_four_scene_classes_registered(self):
        self.assertEqual(KINDS, {d["kind"] for d in REG["datasets"]})

    def test_unacquired_datasets_are_explicitly_unknown(self):
        for d in REG["datasets"]:
            if d["acquisition"] == "未获得":
                self.assertEqual("UNKNOWN", d["version"], d["id"])
                self.assertEqual("UNKNOWN", d["license_status"], d["id"])
                self.assertIn("blocking_gap", d, "%s 未说明缺口" % d["id"])
                self.assertEqual([], d["usable_for"],
                                 "%s 没有数据却声明了用途" % d["id"])

    def test_every_required_metric_is_statused(self):
        self.assertTrue(REQUIRED_METRICS <= set(REG["required_metrics"]),
                        "缺指标项: %s" % (REQUIRED_METRICS - set(REG["required_metrics"])))
        for k, v in REG["required_metrics"].items():
            if k == "$note":
                continue
            self.assertTrue(v.startswith(("PRODUCED", "MISSING", "PARTIAL")),
                            "%s 状态词非法: %s" % (k, v))

    def test_missing_metrics_are_not_silently_dropped(self):
        """MISSING 必须带原因，否则三个月后没人知道它为什么缺。"""
        for k, v in REG["required_metrics"].items():
            if k != "$note" and v.startswith("MISSING"):
                self.assertIn("—", v, "%s 标了 MISSING 却没写原因" % k)

    def test_synthetic_dataset_carries_no_absolute_accuracy_claim(self):
        synth = next(d for d in REG["datasets"] if d["kind"] == "synthetic_tunnel")
        self.assertIn("绝对精度声称", synth["not_usable_for"])
        self.assertIn("合成数据", synth["warning"])

    def test_fusion_claim_blocked_until_data_exists(self):
        fusion = REG["fusion_baselines"]
        self.assertEqual("MISSING", fusion["imu"])
        self.assertIn("没有依据", fusion["note"])


if __name__ == "__main__":
    unittest.main()
