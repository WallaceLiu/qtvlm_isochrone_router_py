"""轻量离屏墨卡托投影。

路由运动本身使用经纬度，但 qtVlm 的三角形方向、尾流和 distIso 剪枝
使用屏幕像素。本模块提供等价的 (x 向东, y 向下) 平面，不依赖 Qt。
"""

from __future__ import annotations

import math

from .debug import trace
from .geo import reduce_lon

MAX_LAT = 85.05112878


def _mercator(lat: float) -> float:
    """纬度转墨卡托 y 坐标（弧度）。"""
    lat = max(-MAX_LAT, min(MAX_LAT, lat))
    return math.log(math.tan(math.pi / 4.0 + math.radians(lat) / 2.0))


class Projection:
    """球面墨卡托：x 向东、y 向下，scale 为每弧度像素数。"""

    def __init__(self, lon0: float, lat0: float, scale: float = 1000.0) -> None:
        """以 (lon0, lat0) 为投影中心，scale 为每弧度像素数。"""
        self.lon0 = lon0
        self.lat0 = lat0
        self.scale = max(1e-9, float(scale))
        self._merc0 = _mercator(lat0)

    @classmethod
    def from_route(
        cls, start_lon: float, start_lat: float, end_lon: float, end_lat: float, width_px: float = 1200.0
    ) -> "Projection":
        """根据起终点自动选择中心与比例尺。

        参数：
          start_lon/start_lat/end_lon/end_lat: 起终点经纬度。
          width_px: 目标投影宽度（像素）。
        返回：
          Projection 实例。
        """
        # 用最短路径中点，避免跨日期变更线时投影异常。
        lon0 = reduce_lon(start_lon + reduce_lon(end_lon - start_lon) / 2.0)
        lat0 = (start_lat + end_lat) / 2.0
        probe = cls(lon0, lat0, 1.0)
        x0, y0 = probe.project(start_lon, start_lat)
        x1, y1 = probe.project(end_lon, end_lat)
        span = max(abs(x1 - x0), abs(y1 - y0), 1e-9)
        projection = cls(lon0, lat0, width_px / span)
        trace("Projection.from_route", center=(round(lon0, 4), round(lat0, 4)), scale=round(projection.scale, 3))
        return projection

    # 经纬度 → 屏幕坐标；经度差按最短方向回绕。
    def project(self, lon: float, lat: float) -> tuple[float, float]:
        """经纬度 → 屏幕坐标。"""
        x = self.scale * math.radians(reduce_lon(lon - self.lon0))
        y = -self.scale * (_mercator(lat) - self._merc0)
        return x, y

    # 屏幕坐标 → 经纬度（投影逆变换）。
    def unproject(self, x: float, y: float) -> tuple[float, float]:
        """屏幕坐标 → 经纬度。"""
        lon = self.lon0 + math.degrees(x / self.scale)
        merc = self._merc0 - y / self.scale
        lat = math.degrees(2.0 * math.atan(math.exp(merc)) - math.pi / 2.0)
        return reduce_lon(lon), lat

    # 指定纬度处每海里对应的像素数，用于把 maxDist 从海里换算成屏幕距离。
    def px_per_nm(self, lat: float) -> float:
        """指定纬度处每海里的近似像素数。"""
        coslat = max(1e-6, abs(math.cos(math.radians(lat))))
        return self.scale * math.radians(1.0 / 60.0) / coslat
