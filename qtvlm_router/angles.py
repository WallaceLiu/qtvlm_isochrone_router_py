"""角度工具，沿用 qtVlm 的“度”约定。

所有函数使用度。``A360`` 循环归一到 ``[0, 360)``；``A180`` 只做一次
±360 修正（对应 qtVlm 的 ``Util::A180``）；``wrap180`` 用于相对角，
归一到 ``[-180, 180)``。
"""

from __future__ import annotations

import math


def a360(a: float) -> float:
    """把角度归一到 ``[0, 360)``。
    参数：
    - float
    """
    return a % 360.0


def a180(a: float) -> float:
    """只做一次 ±360 修正，对应 qtVlm 的 ``Util::A180``。"""
    if abs(a) > 180.0:
        return a - math.copysign(360.0, a)
    return a


def wrap180(a: float) -> float:
    """把相对角归一到 ``[-180, 180)``。"""
    return (a + 180.0) % 360.0 - 180.0


def my_diff_angle(a1: float, a2: float) -> float:
    """qtVlm 的 ``myDiffAngle``：先取绝对值，符号会被丢弃。"""
    return abs(a360(abs(a1) + 180.0 - abs(a2)) - 180.0)


def my_signed_diff_angle(a1: float, a2: float) -> float:
    """带符号版本的 :func:`my_diff_angle`。"""
    return a360(abs(a1) + 180.0 - abs(a2)) - 180.0


def angle_between(a1: float, a2: float) -> float:
    """两个方位角之间的最小绝对差。"""
    return abs(wrap180(a1 - a2))
