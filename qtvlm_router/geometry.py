"""路由使用的小型计算几何工具。

输入均为二维点 ``(x, y)``：qtVlm 使用屏幕坐标的地方我们传入投影坐标，
海岸线/障碍判断则传经纬度。
"""

from __future__ import annotations

import math
from typing import Iterable, List, Sequence, Tuple

Point = Tuple[float, float]

EPS = 1e-12


def orientation(a: Point, b: Point, c: Point) -> int:
    """返回 +1 左转、-1 右转、0 共线（与 qtVlm 的 Triangle 符号一致）。"""
    ax, ay = a
    bx, by = b
    cx, cy = c
    cross = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax)
    if cross > EPS:
        return 1
    if cross < -EPS:
        return -1
    return 0


def _on_segment(a: Point, b: Point, p: Point) -> bool:
    """判断点 p 是否落在线段 ab 的包围盒内。"""
    return (
        min(a[0], b[0]) - EPS <= p[0] <= max(a[0], b[0]) + EPS
        and min(a[1], b[1]) - EPS <= p[1] <= max(a[1], b[1]) + EPS
    )


def segments_intersect(a: Point, b: Point, c: Point, d: Point) -> bool:
    """判断闭线段 ``ab`` 与 ``cd`` 是否相交（含共线重叠）。"""
    o1 = orientation(a, b, c)
    o2 = orientation(a, b, d)
    o3 = orientation(c, d, a)
    o4 = orientation(c, d, b)

    if o1 != o2 and o3 != o4:
        return True
    if o1 == 0 and _on_segment(a, b, c):
        return True
    if o2 == 0 and _on_segment(a, b, d):
        return True
    if o3 == 0 and _on_segment(c, d, a):
        return True
    if o4 == 0 and _on_segment(c, d, b):
        return True
    return False


# 点到线段的最短距离（投影参数夹到 [0,1]）。
def point_segment_distance(p: Point, a: Point, b: Point) -> float:
    """点到线段的最短距离。"""
    px, py = p
    ax, ay = a
    bx, by = b
    dx = bx - ax
    dy = by - ay
    denom = dx * dx + dy * dy
    if denom <= EPS:
        return math.hypot(px - ax, py - ay)
    t = ((px - ax) * dx + (py - ay) * dy) / denom
    t = max(0.0, min(1.0, t))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


# 点到折线的最短距离，用于 distIso（屏幕坐标）。
def point_polyline_distance(p: Point, polyline: Sequence[Point]) -> float:
    """点到折线的最短距离。"""
    if not polyline:
        return 1e6
    if len(polyline) == 1:
        return math.hypot(p[0] - polyline[0][0], p[1] - polyline[0][1])
    return min(point_segment_distance(p, polyline[i], polyline[i + 1]) for i in range(len(polyline) - 1))


def point_in_polygon(p: Point, polygon: Sequence[Point]) -> bool:
    """射线法判断点是否在多边形内；边界上的点算作内部。"""
    if len(polygon) < 3:
        return False
    x, y = p
    inside = False
    n = len(polygon)
    for i in range(n):
        ax, ay = polygon[i]
        bx, by = polygon[(i + 1) % n]
        # 边界判断
        if orientation((ax, ay), (bx, by), p) == 0 and _on_segment((ax, ay), (bx, by), p):
            return True
        if (ay > y) != (by > y):
            xin = (bx - ax) * (y - ay) / (by - ay) + ax
            if x < xin:
                inside = not inside
    return inside


# 单调链凸包，用于近似 shapeIso 的已扫过区域。
def convex_hull(points: Iterable[Point]) -> List[Point]:
    """单调链凸包（用于近似已扫过区域）。"""
    pts = sorted(set((float(x), float(y)) for x, y in points))
    if len(pts) <= 1:
        return pts

    def cross(o: Point, a: Point, b: Point) -> float:
        """三点叉积，用于判断凸包转向。"""
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower: List[Point] = []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= EPS:
            lower.pop()
        lower.append(p)

    upper: List[Point] = []
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= EPS:
            upper.pop()
        upper.append(p)

    hull = lower[:-1] + upper[:-1]
    return hull if len(hull) >= 3 else pts


# 点是否在三角形内（用于尾流楔形判断）。
def point_in_triangle(p: Point, a: Point, b: Point, c: Point) -> bool:
    """点是否在三角形内（含边界）。"""
    o1 = orientation(a, b, p)
    o2 = orientation(b, c, p)
    o3 = orientation(c, a, p)
    has_neg = (o1 < 0) or (o2 < 0) or (o3 < 0)
    has_pos = (o1 > 0) or (o2 > 0) or (o3 > 0)
    return not (has_neg and has_pos)


# 沿 a→b 方向把 b 延长 factor 倍（抽稀分界线用）。
def extend_ray(a: Point, b: Point, factor: float) -> Point:
    """把 ``b`` 沿 ``a→b`` 方向延长 ``factor`` 倍。"""
    return (a[0] + (b[0] - a[0]) * factor, a[1] + (b[1] - a[1]) * factor)


# 两向量夹角（度，[0,180]），用于抽稀/平滑的夹角准则。
def vector_angle(a: Point, b: Point) -> float:
    """向量 ``a``、``b`` 的夹角（度，[0, 180]）。"""
    la = math.hypot(*a)
    lb = math.hypot(*b)
    if la < EPS or lb < EPS:
        return 0.0
    cosang = max(-1.0, min(1.0, (a[0] * b[0] + a[1] * b[1]) / (la * lb)))
    return math.degrees(math.acos(cosang))
