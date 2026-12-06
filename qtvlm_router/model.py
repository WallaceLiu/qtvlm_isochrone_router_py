"""路由与序列化共用的数据模型。"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import List, Optional


@dataclass
class VlmPoint:
    """路由顶点。

    ``origin`` 指向上一条等时线上的父点；已完成的等时线不再修改，
    因此这些引用始终有效。
    """

    lon: float
    lat: float
    eta: float  # UTC 时间戳（秒）

    origin: Optional["VlmPoint"] = None
    origin_nb: int = 0
    iso_index: int = -1

    is_start: bool = False
    is_dead: bool = False
    is_broken: bool = False
    not_simplificable: bool = False

    wind_speed: float = 0.0  # 节
    wind_angle: float = 0.0  # 来向，度
    current_speed: float = -1.0  # 节；负值表示无流
    current_angle: float = 0.0  # 来向，度

    cap_origin: float = 0.0  # 相对父点的航迹向，度
    cap_start: float = 0.0  # 到起点的方位，度
    cap_arrival: float = 0.0  # 到终点的方位，度

    dist_start: float = 0.0  # 到起点的直线距离，海里
    dist_arrival: float = 0.0  # 到终点的直线距离，海里
    dist_origin: float = 0.0  # 到父点的大圆距离，海里
    dist_iso: float = 1e6  # 到上一等时线的屏幕距离

    x: float = 0.0  # 投影坐标，y 向下
    y: float = 0.0
    speed: float = 1e5  # 快速模型 SOG（未使用时为哨兵值）

    x_p1: float = 1e5
    y_p1: float = 1e5
    x_m1: float = 1e5
    y_m1: float = 1e5

    found_by_newton: bool = False
    requested_cap: float = 0.0


@dataclass
class Isochrone:
    """一条等时线：共享 ETA 的路由点集合。"""

    points: List[VlmPoint] = field(default_factory=list)
    eta: float = 0.0
    index: int = 0


@dataclass
class RouteResult:
    """路由最终结果：路径点、ETA、到达标志、等时线数量与警告。"""

    points: List[VlmPoint] = field(default_factory=list)
    final_eta: float = 0.0
    arrived: bool = False
    isochrones: int = 0
    warnings: List[str] = field(default_factory=list)
