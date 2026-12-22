#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""C-T3 外协数据分析：读 data_template.csv，判定 J1–J4。

用法：
  python analyze_slam.py data_template.csv
判据在 PREREGISTRATION.md 预注册，阈值不许事后挪。"""
import csv
import math
import sys

J1_ATE = 0.5
J2_DELTA = 0.3
J3_RATIO = 3.0
J4_CV = 0.3


def load(path):
    with open(path, encoding='utf-8-sig', newline='') as f:
        rows = []
        for r in csv.DictReader(f):
            if not r.get('run_id') or r['run_id'].startswith('#'):
                continue
            try:
                r['ate'] = float(r['ate_m_per_100m'])
                r['compl'] = float(r['completeness'])
            except (ValueError, KeyError):
                continue
            rows.append(r)
        return rows


def main(path):
    rows = load(path)
    if not rows:
        print('E0: 无有效数据行（ate_m_per_100m/completeness 需为数值）')
        return 2

    def sub(**kw):
        out = rows
        for k, v in kw.items():
            out = [r for r in out if str(r.get(k)) == str(v)]
        return out

    rot = sub(rotation_on='1', feature_level='featured')
    nor = sub(rotation_on='0', feature_level='featured')
    feat = sub(feature_level='featured', rotation_on='1')
    plain = sub(feature_level='plain', rotation_on='1')

    verdicts = []

    # J1: 各格 ATE
    if rows:
        best = min(r['ate'] for r in rows)
        ok = best < J1_ATE
        verdicts.append(('J1', ok, 'best_ate=%.3f (thr %.2f)' % (best, J1_ATE)))

    # J2: 旋转 vs 禁旋转完整度差
    if rot and nor:
        d = sum(r['compl'] for r in rot) / len(rot) - sum(r['compl'] for r in nor) / len(nor)
        verdicts.append(('J2', d >= J2_DELTA, 'delta_compl=%.3f (thr %.2f)' % (d, J2_DELTA)))
    else:
        verdicts.append(('J2', False, 'E0: 缺对照数据'))

    # J3: 有特征 vs 无特征 ATE 比
    if feat and plain:
        a = sum(r['ate'] for r in feat) / len(feat)
        b = sum(r['ate'] for r in plain) / len(plain)
        ratio = b / a if a > 0 else float('inf')
        verdicts.append(('J3', ratio >= J3_RATIO, 'ratio=%.2f (thr %.1f)' % (ratio, J3_RATIO)))
    else:
        verdicts.append(('J3', False, 'E0: 缺对照数据'))

    # J4: 同段 3 遍重复性（CV）
    by_seg = {}
    for r in rows:
        by_seg.setdefault(r['segment_id'], []).append(r['ate'])
    cvs = []
    for seg, ates in by_seg.items():
        if len(ates) >= 3:
            m = sum(ates) / len(ates)
            sd = math.sqrt(sum((a - m) ** 2 for a in ates) / (len(ates) - 1))
            cvs.append(sd / m if m else 0.0)
    if cvs:
        cv = max(cvs)
        verdicts.append(('J4', cv < J4_CV, 'max_cv=%.3f (thr %.2f)' % (cv, J4_CV)))
    else:
        verdicts.append(('J4', False, 'E0: 同段重复不足 3 遍'))

    print('C-T3 外协判定')
    for name, ok, msg in verdicts:
        print('  %s  %-8s  %s' % (name, 'PASS' if ok else 'FAIL', msg))
    return 0 if all(v[1] for v in verdicts) else 1


if __name__ == '__main__':
    sys.exit(main(sys.argv[1] if len(sys.argv) > 1 else 'data_template.csv'))
