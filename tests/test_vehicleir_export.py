# -*- coding: utf-8 -*-
"""test_vehicleir_export.py — 观测导出的诚实性回归锁。

核心主张不是"能生成 JSON"，而是：**不给误差证据就不许声称已知精度**。
拆项即挂（手动变异验证过）：
  - 允许协方差填 0 → test_zero_covariance_refused / test_no_ate_refused 挂
  - J1 不过仍报 ok → test_failed_prereg_degrades_health 挂
  - 丢掉坐标系/时钟域 → test_frame_and_clock_mandatory 挂
"""
import io
import os
import unittest

from vehicleir_export import ExportRefused, export_row, self_check

ROW_PASS = {"ate_rmse_m": 3.901, "ate_m_per_100m": 3.98, "j1_pass": True}
ROW_FAIL = {"ate_rmse_m": 3.901, "ate_m_per_100m": 3.98, "j1_pass": False}


def mk(row, **kw):
    args = dict(sequence=1, timestamp_ns=1_000_000_000, pose_xy_m=(1.0, 2.0))
    args.update(kw)
    return export_row(row, **args)


class TestExport(unittest.TestCase):

    def test_covariance_derived_from_ate(self):
        msg = mk(ROW_PASS)
        self.assertEqual([3.901 ** 2, 3.901 ** 2], msg["uncertainty"]["covariance"])
        self.assertEqual("known", msg["uncertainty"]["status"])
        self.assertEqual([], self_check(msg))

    def test_no_ate_refused(self):
        """没有误差统计 → 拒。原路（默认 0）等于谎报完全精确。"""
        with self.assertRaises(ExportRefused):
            mk({"ate_rmse_m": 0, "j1_pass": True})
        with self.assertRaises(ExportRefused):
            mk({"j1_pass": True})
        with self.assertRaises(ExportRefused):
            mk({"ate_rmse_m": None, "j1_pass": True})

    def test_failed_prereg_degrades_health(self):
        msg = mk(ROW_FAIL)
        self.assertEqual("degraded", msg["health"]["status"])
        self.assertTrue(any("j1_ate_pass=False" in d for d in msg["health"]["diagnostics"]))

    def test_unknown_judgement_refused(self):
        with self.assertRaises(ExportRefused):
            mk({"ate_rmse_m": 1.0})          # j1_pass 未跑 → 不得导出

    def test_frame_and_clock_mandatory(self):
        """坐标系/时钟域留空必须被自检抓到——隐式坐标系是跨仓联调的第一号事故源。"""
        for bad in ("", None):
            problems = self_check(mk(ROW_PASS, frame_id=bad))
            self.assertIn("frame/clock must be explicit", problems, repr(bad))
        problems = self_check(mk(ROW_PASS, clock_domain=None))
        self.assertIn("frame/clock must be explicit", problems)

    def test_sequence_must_be_valid(self):
        for bad in (-1, "3", None):
            with self.assertRaises(ExportRefused):
                mk(ROW_PASS, sequence=bad)

    def test_provenance_records_license_unknown_not_asserted(self):
        """许可未核实时必须写 UNKNOWN，不得留空也不得默认宽松。"""
        msg = mk(ROW_PASS)
        self.assertEqual("UNKNOWN", msg["provenance"]["license_status"])
        self.assertEqual("vehicle-universal-ir/contract-card", msg["provenance"]["contract"])

    def test_no_cross_repo_import_path_dependency(self):
        """耦合只允许走契约名/版本，不得出现对方仓的模块路径。"""
        here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        with io.open(os.path.join(here, "vehicleir_export.py"), encoding="utf-8") as fh:
            src = fh.read()
        for forbidden in ("from kernel", "import kernel", "vehicle-universal-ir/kernel"):
            self.assertNotIn(forbidden, src)


if __name__ == "__main__":
    unittest.main()
