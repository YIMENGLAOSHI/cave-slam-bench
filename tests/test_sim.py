# -*- coding: utf-8 -*-
"""cave-slam-bench 单元测试（零依赖，python -m unittest discover tests）。"""
import io
import json
import math
import os
import random
import sys
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'tools'))
import slam_bench as sb  # noqa: E402


class TestGeometry(unittest.TestCase):
    def test_ray_cast_wall(self):
        # 正右方 2 m 处有墙（x=2），从原点沿 +x 打射线
        segs = [(2.0, -5.0, 2.0, 5.0)]
        r, hit = sb.ray_cast(0.0, 0.0, 0.0, segs, 30.0)
        self.assertTrue(hit)
        self.assertAlmostEqual(r, 2.0, places=6)

    def test_scan_to_2d_hits_wall(self):
        segs = [(2.0, -5.0, 2.0, 5.0)]
        scan = sb.make_scan(0.0, 0.0, 0.0, segs, random.Random(0), noise=0.0)
        pts = sb.scan_to_2d(scan)
        front = [p for p in pts if abs(p[1]) < 0.5 and p[0] > 1.0]
        self.assertGreater(len(front), 3)
        for p in front:
            self.assertAlmostEqual(p[0], 2.0, delta=0.05)


class TestLines(unittest.TestCase):
    def test_segment_long_wall(self):
        pts = [(x, 2.0) for x in [i * 0.5 for i in range(-20, 21)]]
        lines = sb._segment_lines(pts)
        self.assertGreaterEqual(len(lines), 1)
        # 至少有一条线接近 y=2（d≈±2，n≈(0,±1)）
        ok = any(abs(abs(L[2]) - 2.0) < 0.05 for L in lines)
        self.assertTrue(ok, lines)

    def test_corner_breaks(self):
        pts = [(x, 0.0) for x in [i * 0.3 for i in range(0, 10)]]
        pts += [(3.0, y) for y in [i * 0.3 for i in range(0, 10)]]
        lines = sb._segment_lines(pts)
        self.assertGreaterEqual(len(lines), 2)

    def test_transform_line_roundtrip(self):
        L = (0.0, 1.0, 2.0, -5.0, 5.0)   # y=2 水平线
        L2 = sb._transform_line(L, 1.0, 0.0, 0.0)  # 线右移（新帧 x' = x-1）
        self.assertAlmostEqual(L2[2], 2.0, delta=0.05)


class TestCSM(unittest.TestCase):
    def test_true_shift_recovered(self):
        sT = sb.corridor_segments(True)
        prev = sb.scan_to_2d(sb.make_scan(30, 0, 0, sT, random.Random(100)))
        cur = sb.scan_to_2d(sb.make_scan(32, 0, 0, sT, random.Random(101)))
        cur = [p for p in cur if p[0] ** 2 + p[1] ** 2 < 144.0]
        lines = sb._segment_lines(prev)
        dx, dy, da, sc = sb._csm_search(cur, None, None, None,
                                        (2.0, 0.0, 0.0), lines=lines)
        self.assertGreater(sc, 50.0)
        self.assertAlmostEqual(dx, 2.0, delta=0.15)

    def test_selftest(self):
        self.assertEqual(sb.selftest(), 0)


class TestResults(unittest.TestCase):
    def test_slam_results_file(self):
        path = os.path.join(ROOT, 'docs', 'slam_results.json')
        self.assertTrue(os.path.isfile(path), '先运行 python tools/slam_bench.py')
        with io.open(path, encoding='utf-8') as fh:
            d = json.load(fh)
        self.assertEqual(len(d['rows']), 4)
        # 负对照必须成立（基准有效性）
        self.assertTrue(d['negative_control_C1_degenerate_corridor'])
        self.assertTrue(d['negative_control_C2_no_rotate'])
        # J2 旋转格必须过、禁旋转必须不过
        for r in d['rows']:
            if r['rotate']:
                self.assertTrue(r['j2_pass'], r)
            else:
                self.assertFalse(r['j2_pass'], r)


if __name__ == '__main__':
    unittest.main()
