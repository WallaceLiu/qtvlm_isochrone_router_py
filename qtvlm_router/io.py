"""配置读取、时间解析与路由结果序列化。"""

from __future__ import annotations

import csv
import io
import json
import math
import sys
from datetime import datetime, timezone
from typing import Any, Optional, Tuple

import tomllib

from .angles import wrap180
from .debug import trace
from .model import RouteResult
from .params import RoutageParams
from .polar import Polar


# 读取 TOML/JSON 配置文件。
def load_config(path: str) -> dict:
    """读取 TOML/JSON 配置文件。"""
    trace("load_config", path=path)
    with open(path, "rb") as handle:
        if path.lower().endswith(".toml"):
            return tomllib.load(handle)
        # 非 TOML 扩展名按 JSON 读取。
        handle.seek(0)
        return json.load(handle)


# CLI 约定 LAT,LON；返回 (lat, lon)。
def parse_lat_lon(text: str) -> Tuple[float, float]:
    """解析 ``LAT,LON``（CLI 约定），返回 ``(lat, lon)``。"""
    parts = [part.strip() for part in str(text).replace(";", ",").split(",")]
    if len(parts) != 2:
        raise ValueError(f"expected LAT,LON, got {text!r}")
    lat, lon = float(parts[0]), float(parts[1])
    if not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0):
        raise ValueError(f"coordinate out of range: {text!r}")
    return lat, lon


# ISO-8601 转 UTC epoch 秒；无时区按 UTC 处理。
def parse_time(text: str) -> float:
    """把 ISO-8601 解析为 epoch 秒；无时区时按 UTC 处理。"""
    raw = str(text).strip()
    if not raw:
        raise ValueError("empty time")
    if raw.endswith("Z"):
        raw = raw[:-1] + "+00:00"
    dt = datetime.fromisoformat(raw)
    if dt.tzinfo is None:
        dt = dt.replace(tzinfo=timezone.utc)
    return dt.timestamp()


# epoch 秒转 ISO-8601 Z；无界或超大值返回 None。
def iso_time(epoch: Optional[float]) -> Optional[str]:
    """epoch 秒转 ISO-8601 Z；无效/无界返回 None。"""
    if epoch is None:
        return None
    try:
        value = float(epoch)
    except (TypeError, ValueError):
        return None
    # 9999-12-31T23:59:59Z; UniformWind uses 1e18 to mean "unbounded".
    if not math.isfinite(value) or abs(value) > 253402300799:
        return None
    dt = datetime.fromtimestamp(value, tz=timezone.utc)
    return dt.strftime("%Y-%m-%dT%H:%M:%SZ")


# 单个路由点的输出字典（经纬度、ETA、SOG/COG、TWA/TWS、流）。
def route_point_dict(index: int, point) -> dict:
    """把单个 VlmPoint 转为输出字典。

    参数：
      index: 路径点序号。
      point: VlmPoint。
    返回：
      dict，包含经纬度、ETA、SOG/COG、TWA/TWS 和流信息。
    """
    twa = None
    if point.wind_speed > 0:
        twa = abs(wrap180(point.cap_origin - point.wind_angle))
    return {
        "index": index,
        "lat": round(point.lat, 6),
        "lon": round(point.lon, 6),
        "eta": iso_time(point.eta),
        "sog": None if point.speed >= 1e4 else round(point.speed, 3),
        "cog": round(point.cap_origin, 3),
        "twa": None if twa is None else round(twa, 3),
        "tws": round(point.wind_speed, 3),
        "current_speed": None if point.current_speed < 0 else round(point.current_speed, 3),
        "current_dir": None if point.current_speed < 0 else round(point.current_angle, 3),
        "dist_arrival": round(point.dist_arrival, 3),
    }


# 完整结果字典（JSON schema v1）：参数、起终点、ETA、路径点、警告。
def result_to_dict(
    result: RouteResult,
    params: Optional[RoutageParams] = None,
    start: Optional[Tuple[float, float]] = None,
    arrival: Optional[Tuple[float, float]] = None,
    propulsion: Optional[dict] = None,
) -> dict:
    """组装 JSON schema v1 的完整结果字典。

    参数：
      result: 路由结果。
      params: 生效参数快照。
      start/arrival: 起点/终点 (lat, lon)。
      propulsion: 推进模型元数据。
    返回：
      dict，可直接 json.dumps。
    """
    payload = {
        "schema_version": 1,
        "params": params.to_dict() if params is not None else None,
        "propulsion": propulsion,
        "start": None,
        "arrival": None,
        "final_eta": iso_time(result.final_eta),
        "arrived": bool(result.arrived),
        "isochrones": int(result.isochrones),
        "warnings": list(result.warnings),
        "route": [route_point_dict(i, p) for i, p in enumerate(result.points)],
    }
    if start is not None:
        payload["start"] = {
            "lat": start[0],
            "lon": start[1],
            "eta": iso_time(result.points[0].eta if result.points else 0.0),
        }
    if arrival is not None:
        payload["arrival"] = {"lat": arrival[0], "lon": arrival[1]}
    return payload


# 按 JSON/GeoJSON/CSV 写出；path 为 None 或 '-' 时写 stdout。
def write_result(
    result: RouteResult,
    path: Optional[str],
    fmt: str = "json",
    params: Optional[RoutageParams] = None,
    start: Optional[Tuple[float, float]] = None,
    arrival: Optional[Tuple[float, float]] = None,
    propulsion: Optional[dict] = None,
) -> None:
    """按 JSON/GeoJSON/CSV 写出路由结果。

    参数：
      result: 路由结果。
      path: 输出路径；None 或 '-' 表示 stdout。
      fmt: 输出格式。
      params/start/arrival/propulsion: 附加到 JSON 输出的元数据。
    """
    fmt = (fmt or "json").lower()
    trace(
        "write_result",
        path=path,
        fmt=fmt,
        points=len(result.points),
        arrived=result.arrived,
        final_eta=result.final_eta,
    )
    if fmt == "json":
        text = json.dumps(
            result_to_dict(result, params, start, arrival, propulsion),
            ensure_ascii=False,
            indent=2,
        )
    elif fmt == "geojson":
        coords = [[p.lon, p.lat] for p in result.points]
        text = json.dumps(
            {
                "type": "Feature",
                "geometry": {"type": "LineString", "coordinates": coords},
                "properties": {
                    "arrived": result.arrived,
                    "final_eta": iso_time(result.final_eta),
                    "isochrones": result.isochrones,
                    "warnings": result.warnings,
                    "propulsion": propulsion,
                },
            },
            ensure_ascii=False,
            indent=2,
        )
    elif fmt == "csv":
        buffer = io.StringIO()
        writer = csv.writer(buffer)
        writer.writerow(["index", "lat", "lon", "eta", "sog", "cog", "tws", "twa"])
        for i, p in enumerate(result.points):
            twa = abs(wrap180(p.cap_origin - p.wind_angle)) if p.wind_speed > 0 else ""
            writer.writerow(
                [i, p.lat, p.lon, iso_time(p.eta), "" if p.speed >= 1e4 else p.speed, p.cap_origin, p.wind_speed, twa]
            )
        text = buffer.getvalue()
    else:
        raise ValueError(f"unknown output format: {fmt}")

    if path is None or path == "-":
        sys.stdout.write(text)
        if not text.endswith("\n"):
            sys.stdout.write("\n")
        return
    assert path is not None
    with open(path, "w", encoding="utf-8") as handle:
        handle.write(text)
        if not text.endswith("\n"):
            handle.write("\n")


# 描述风/流/浪场的时间范围与网格信息，供 validate 输出。
def describe_field(field) -> dict:
    """描述风/流/浪场的时间范围与网格，供 validate 输出。"""
    trace("describe_field", type=type(field).__name__)
    payload: dict[str, Any] = {
        "type": type(field).__name__,
        "min_time": iso_time(getattr(field, "min_time", None)),
        "max_time": iso_time(getattr(field, "max_time", None)),
    }
    times = getattr(field, "times", None)
    if times is not None and len(times) > 0:
        payload["time_steps"] = int(len(times))
        payload["first_time"] = iso_time(float(times[0]))
        payload["last_time"] = iso_time(float(times[-1]))
    lats = getattr(field, "lats", None)
    lons = getattr(field, "lons", None)
    if lats is not None and lons is not None:
        payload["latitude_step_count"] = int(len(lats))
        payload["longitude_step_count"] = int(len(lons))
        payload["latitude_range"] = [float(lats[0]), float(lats[-1])]
        payload["longitude_range"] = [float(lons[0]), float(lons[-1])]
    return payload


# 极曲线元数据。
def polar_info(polar: Polar) -> dict:
    """返回极曲线元数据。"""
    return polar.info()
