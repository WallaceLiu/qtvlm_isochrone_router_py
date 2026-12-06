"""地理计算基础函数，保持 qtVlm 的单位与公式。

距离用海里，角度用度；风/流方向默认是“来向”（FROM）。运动位移采用
qtVlm 的中纬度近似，而不是大圆终点公式，便于与原实现逐点对照。
"""

from __future__ import annotations

import math

from .angles import a360

EARTH_RADIUS_NM = 6378.0 / 1.852
NM_PER_DEG_LAT = 60.0


def clamp(value: float, lo: float, hi: float) -> float:
    """把数值夹到 [lo, hi]。"""
    return lo if value < lo else hi if value > hi else value


def reduce_lon(delta: float) -> float:
    """把经度差归一到 ``[-180, 180)``。"""
    return (delta + 180.0) % 360.0 - 180.0


def dest_point(lat: float, lon: float, heading_deg: float, distance_nm: float) -> tuple[float, float]:
    """qtVlm 使用的中纬度位移（不是大圆终点公式）。

    对应 ``Util::getCoordFromDistanceAngle``。若要与原实现逐点对照，
    必须保留这个近似。
    """
    if abs(lat) >= 89.9:
        return lat, lon
    lat_r = math.radians(lat)
    lon_r = math.radians(lon)
    hdg = math.radians(heading_deg)
    d = math.radians(distance_nm / NM_PER_DEG_LAT)

    new_lat = lat_r + d * math.cos(hdg)
    t_lat = (lat_r + new_lat) / 2.0
    new_lon = lon_r + (d * math.sin(hdg)) / math.cos(t_lat)
    new_lon = (new_lon + math.pi) % (2.0 * math.pi) - math.pi
    return math.degrees(new_lat), math.degrees(new_lon)


def great_circle(lon0: float, lat0: float, lon1: float, lat1: float) -> tuple[float, float]:
    """返回两点间的 ``(大圆距离/海里, 初始方位/度)``。"""
    lat0_r = math.radians(lat0)
    lat1_r = math.radians(lat1)
    dlon = reduce_lon(lon1 - lon0)
    dlon_r = math.radians(dlon)

    cosang = math.sin(lat0_r) * math.sin(lat1_r) + math.cos(lat0_r) * math.cos(lat1_r) * math.cos(dlon_r)
    cosang = clamp(cosang, -1.0, 1.0)
    distance = EARTH_RADIUS_NM * math.acos(cosang)

    az = math.atan2(
        math.sin(dlon_r) * math.cos(lat1_r),
        math.cos(lat0_r) * math.sin(lat1_r) - math.sin(lat0_r) * math.cos(lat1_r) * math.cos(dlon_r),
    )
    return distance, a360(math.degrees(az))


def loxodrome_bearing(lon0: float, lat0: float, lon1: float, lat1: float) -> float:
    """点 0 到点 1 的恒向线方位。"""
    lat0_r = math.radians(lat0)
    lat1_r = math.radians(lat1)
    l0 = math.log(math.tan(math.pi / 4.0 + lat0_r / 2.0))
    l1 = math.log(math.tan(math.pi / 4.0 + lat1_r / 2.0))
    return a360(math.degrees(math.atan2(reduce_lon(lon1 - lon0), l1 - l0)))


def loxodrome_distance(lon0: float, lat0: float, lon1: float, lat1: float) -> float:
    """恒向线距离（海里）。"""
    lat0_r = math.radians(lat0)
    lat1_r = math.radians(lat1)
    l0 = math.log(math.tan(math.pi / 4.0 + lat0_r / 2.0))
    l1 = math.log(math.tan(math.pi / 4.0 + lat1_r / 2.0))
    if abs(l1 - l0) < 1e-12:
        q = math.cos(lat1_r)
    else:
        q = (lat1_r - lat0_r) / (l1 - l0)
    dlon = math.radians(reduce_lon(lon1 - lon0))
    return math.hypot(lat1_r - lat0_r, q * dlon) * EARTH_RADIUS_NM


def calculate_sum_vect(a1: float, l1: float, a2: float, l2: float) -> tuple[float, float]:
    """罗盘坐标系矢量相加。用于风+流与船+流的合成。

    参数：
    - a1: 方位1/度
    - l1: 长度1
    - a2: 方位2/度
    - l2: 长度2

    返回：
    - speed: 速度
    - bearing: 方位

    """
    e = l1 * math.sin(math.radians(a1)) + l2 * math.sin(math.radians(a2))
    n = l1 * math.cos(math.radians(a1)) + l2 * math.cos(math.radians(a2))
    speed = math.hypot(e, n)
    bearing = a360(math.degrees(math.atan2(e, n)))
    return speed, bearing


def destination_to(
    lat: float, lon: float, target_lat: float, target_lon: float, distance_nm: float
) -> tuple[float, float, float]:
    """便捷函数：从当前点朝目标方向移动指定距离。"""
    _, bearing = great_circle(lon, lat, target_lon, target_lat)
    new_lat, new_lon = dest_point(lat, lon, bearing, distance_nm)
    return new_lat, new_lon, bearing
