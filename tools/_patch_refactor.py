# -*- coding: utf-8 -*-
"""一次性重构补丁：csm_2d 拆 wrapper/_csm_search；ptline_refine 加 normals 参数。"""
import ast

p = 'tools/slam_bench.py'
t = open(p, encoding='utf-8').read()

old1 = '''def csm_2d(src, dst, init=(0.0, 0.0, 0.0)):
    """由粗到细 CSM：返回 (dx, dy, dyaw, score)。
    src/dst 为机器人系 2D 点列；解是 src→dst 的刚体变换。
    平局取离初值近的解——走廊沿轴平顶必须由先验破平，而不是由搜索顺序破平。"""
    grid = _rasterize(dst, CSM_CELL)
    nrms = _normals(dst)
    if not grid or not src:
        return init[0], init[1], init[2], 0'''
new1 = '''def csm_2d(src, dst, init=(0.0, 0.0, 0.0)):
    """由粗到细 CSM：返回 (dx, dy, dyaw, score)。src→dst 刚体变换。"""
    grid = _rasterize(dst, CSM_CELL)
    nrms = _normals(dst)
    return _csm_search(src, grid, dst, nrms, init)


def _csm_search(src, grid, dst, nrms, init):
    if not grid or not src:
        return init[0], init[1], init[2], 0'''
assert old1 in t, 'old1 not found'
t = t.replace(old1, new1)

old2 = '''def ptline_refine(src, dst, init=(0.0, 0.0, 0.0), iters=4):
    """点到线高斯-牛顿精化（Censi 2008 FOVIS 的 2D 形式）。
    dst 按扫描束序排列 → 序号邻域即空间邻域，用于局部直线拟合。"""
    n = len(dst)
    if n < 5 or not src:
        return init
    normals = []
    for j in range(n):
        lo, hi = max(0, j - 2), min(n, j + 3)
        pts = dst[lo:hi]
        ok = all((pts[k][0] - pts[k + 1][0]) ** 2 + (pts[k][1] - pts[k + 1][1]) ** 2 < 0.25
                 for k in range(len(pts) - 1))
        if len(pts) < 3 or not ok:
            normals.append(None)     # 跨墙/龛间断处不拟合
            continue
        cx = sum(p[0] for p in pts) / len(pts)
        cy = sum(p[1] for p in pts) / len(pts)
        sxx = sum((p[0] - cx) ** 2 for p in pts)
        syy = sum((p[1] - cy) ** 2 for p in pts)
        sxy = sum((p[0] - cx) * (p[1] - cy) for p in pts)
        ang = 0.5 * math.atan2(2 * sxy, sxx - syy)
        normals.append((-math.sin(ang), math.cos(ang)))
'''
new2 = '''def ptline_refine(src, dst, init=(0.0, 0.0, 0.0), iters=4, normals=None):
    """点到线高斯-牛顿精化（Censi 2008 FOVIS 的 2D 形式）。
    dst 按扫描束序排列 → 序号邻域即空间邻域；normals 可传入（地图模式）。"""
    n = len(dst)
    if n < 5 or not src:
        return init
    if normals is None:
        normals = _normals(dst)
'''
assert old2 in t, 'old2 not found'
t = t.replace(old2, new2)

t = t.replace('            import types\n', '')

open(p, 'w', encoding='utf-8').write(t)
ast.parse(t)
print('syntax OK')
