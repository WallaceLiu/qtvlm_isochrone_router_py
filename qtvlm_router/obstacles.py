"""海岸线与障碍线集合，纯 Python 线段相交判断。"""

from __future__ import annotations

import json
from typing import Iterable, List, Sequence, Tuple

from .debug import trace
from .geometry import segments_intersect

Segment = Tuple[Tuple[float, float], Tuple[float, float]]


class ObstacleSet:
    def crosses(self, lon1: float, lat1: float, lon2: float, lat2: float) -> bool:
        """基类默认不相交。"""
        return False


class NullObstacle(ObstacleSet):
    pass


# 线段集合：海岸线、障碍线都用它表示。
class SegmentSet(ObstacleSet):
    """由线段集合表示的海岸线/障碍物。"""

    def __init__(self, segments: Iterable[Segment]) -> None:
        """保存去重后的线段集合。"""
        self.segments: List[Segment] = [
            ((float(a[0]), float(a[1])), (float(b[0]), float(b[1]))) for a, b in segments if a != b
        ]

    def __len__(self) -> int:
        """线段数量。"""
        return len(self.segments)

    # 判断一条经纬度线段是否与集合中任一线段相交。
    def crosses(self, lon1: float, lat1: float, lon2: float, lat2: float) -> bool:
        """判断经纬度线段是否与集合中任一线段相交。

        参数：
        - lon1: 线段起点经度
        - lat1: 线段起点纬度
        - lon2: 线段终点经度
        - lat2: 线段终点纬度

        返回：
        - bool，是否相交
        """
        a = (float(lon1), float(lat1))
        b = (float(lon2), float(lat2))
        if a == b:
            return False
        for c, d in self.segments:
            if segments_intersect(a, b, c, d):
                return True
        return False


def _ring_segments(ring: Sequence[Sequence[float]]) -> List[Segment]:
    """把坐标环转成相邻点线段。"""
    segments: List[Segment] = []
    for i in range(len(ring) - 1):
        a, b = ring[i], ring[i + 1]
        segments.append(((float(a[0]), float(a[1])), (float(b[0]), float(b[1]))))
    return segments


def _collect_geometry(geometry: dict, out: List[Segment]) -> None:
    """递归收集 GeoJSON 几何中的线段。"""
    gtype = geometry.get("type")
    coords = geometry.get("coordinates") or []
    if gtype == "LineString":
        out.extend(_ring_segments(coords))
    elif gtype == "MultiLineString":
        for line in coords:
            out.extend(_ring_segments(line))
    elif gtype == "Polygon":
        for ring in coords:
            out.extend(_ring_segments(ring))
    elif gtype == "MultiPolygon":
        for polygon in coords:
            for ring in polygon:
                out.extend(_ring_segments(ring))
    elif gtype == "GeometryCollection":
        for sub in geometry.get("geometries", []):
            _collect_geometry(sub, out)


# 从 GeoJSON 读取 LineString/Polygon/MultiPolygon，转为线段集合。
def load_geojson_obstacles(path: str) -> SegmentSet:
    """从 GeoJSON 读取 LineString/Polygon/MultiPolygon，转为线段集合。
    参数：
    - path: GeoJSON 文件路径
    返回：
    - SegmentSet，线段集合
    """
    with open(path, "r", encoding="utf-8") as handle:
        data = json.load(handle)

    segments: List[Segment] = []
    if isinstance(data, dict) and data.get("type") == "FeatureCollection":
        for feature in data.get("features", []):
            geometry = feature.get("geometry") if isinstance(feature, dict) else None
            if geometry:
                _collect_geometry(geometry, segments)
    elif isinstance(data, dict) and data.get("type") == "Feature":
        geometry = data.get("geometry")
        if geometry:
            _collect_geometry(geometry, segments)
    elif isinstance(data, dict) and "type" in data:
        _collect_geometry(data, segments)
    else:
        raise ValueError(f"unsupported GeoJSON structure: {path}")

    obstacle_set = SegmentSet(segments)
    trace("load_geojson_obstacles", path=path, segments=len(obstacle_set))
    return obstacle_set
