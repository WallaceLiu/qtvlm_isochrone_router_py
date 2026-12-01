"""命令行入口：``qtvlm-route`` / ``python -m qtvlm_router``。"""

from __future__ import annotations

import argparse
import glob
import json
import os
import sys
from dataclasses import fields
from typing import Any, List, Optional, Sequence, Tuple

from . import __version__
from .debug import trace
from .io import (
    describe_field,
    load_config,
    parse_lat_lon,
    parse_time,
    polar_info,
    write_result,
)
from .obstacles import NullObstacle, load_geojson_obstacles
from .params import RoutageParams
from .polar import Polar
from .router import IsochroneRouter
from .wind import (
    UniformWind,
    WindField,
    load_ec_wind,
    load_grib_wind,
    load_smoc_current,
    load_wave,
)

PARAM_KEYS = [f.name for f in fields(RoutageParams)]


# 解析 "A,B" 为两个浮点数。
def _pair(text: str) -> Tuple[float, float]:
    parts = [p.strip() for p in str(text).split(",")]
    if len(parts) != 2:
        raise ValueError(f"expected A,B, got {text!r}")
    return float(parts[0]), float(parts[1])


# 解析 LAT,LON 字符串或 [lat, lon]，返回 (lat, lon)。
def _point(value: Any) -> Tuple[float, float]:
    """从字符串或 [lat, lon] 解析并返回 ``(lat, lon)``。"""
    if isinstance(value, str):
        return parse_lat_lon(value)
    if isinstance(value, (list, tuple)) and len(value) == 2:
        return float(value[0]), float(value[1])
    raise ValueError(f"invalid point: {value!r}")


# 接受 ISO-8601 字符串或数字 epoch，统一为 epoch 秒。
def _as_time(value: Any) -> float:
    if isinstance(value, (int, float)):
        return float(value)
    return parse_time(str(value))


# 展开文件/目录/通配符，去重并保持顺序。
def _expand_paths(values: Any) -> List[str]:
    if values is None:
        return []
    if isinstance(values, str):
        values = [values]
    paths: List[str] = []
    for value in values:
        value = os.path.expanduser(str(value))
        if os.path.isdir(value):
            paths.extend(sorted(glob.glob(os.path.join(value, "*.nc"))))
        else:
            matches = sorted(glob.glob(value))
            paths.extend(matches if matches else [value])
    # 保持顺序并去重。
    seen = set()
    unique = []
    for path in paths:
        if path not in seen:
            seen.add(path)
            unique.append(path)
    return unique


def _cfg(cfg: dict, key: str, default: Any = None) -> Any:
    return cfg.get(key, default)


# 合并配置文件与 CLI 参数，生成 RoutageParams（CLI 优先）。
def _make_params(args: argparse.Namespace, cfg: dict) -> RoutageParams:
    data: dict[str, Any] = {}
    if isinstance(cfg.get("params"), dict):
        data.update(cfg["params"])
    for key in PARAM_KEYS:
        if key in cfg:
            data[key] = cfg[key]
    for key in PARAM_KEYS:
        value = getattr(args, key, None)
        if value is not None:
            data[key] = value
    return RoutageParams.from_mapping(data)


# 按 CLI/配置选择风源，并可选叠加真实海流/海浪。
def _make_fields(args: argparse.Namespace, cfg: dict) -> tuple[WindField, WindField | None, Any]:
    current_nc = getattr(args, "current_nc", None) or _cfg(cfg, "current_nc")
    wave_nc = getattr(args, "wave_nc", None) or _cfg(cfg, "wave_nc")
    current: WindField | None = None
    wave: Any = None

    uniform = getattr(args, "uniform_wind", None) or _cfg(cfg, "uniform_wind")
    if uniform:
        speed, direction = _pair(uniform)
        current_value = getattr(args, "uniform_current", None) or _cfg(cfg, "uniform_current")
        cs, cd = _pair(current_value) if current_value else (0.0, 0.0)
        field = UniformWind(speed, direction, cs, cd)
        if current_nc:
            current = load_smoc_current(_expand_paths(current_nc))
        elif cs > 0.0:
            current = field
        else:
            current = None
        wave = load_wave(_expand_paths(wave_nc)) if wave_nc else None
        trace(
            "make_fields",
            wind="uniform",
            speed=speed,
            direction=direction,
            current_nc=bool(current_nc),
            wave_nc=bool(wave_nc),
        )
        return field, current, wave

    wind_nc = getattr(args, "wind_nc", None) or _cfg(cfg, "wind_nc")
    grib = getattr(args, "grib", None) or _cfg(cfg, "grib")
    if wind_nc:
        wind = load_ec_wind(_expand_paths(wind_nc))
        current = load_smoc_current(_expand_paths(current_nc)) if current_nc else None
        wave = load_wave(_expand_paths(wave_nc)) if wave_nc else None
        trace(
            "make_fields",
            wind="netcdf",
            wind_nc=bool(wind_nc),
            current_nc=bool(current_nc),
            wave_nc=bool(wave_nc),
        )
        return wind, current, wave
    if grib:
        wind = load_grib_wind(_expand_paths(grib))
        current = load_smoc_current(_expand_paths(current_nc)) if current_nc else None
        wave = load_wave(_expand_paths(wave_nc)) if wave_nc else None
        trace(
            "make_fields",
            wind="grib",
            grib=bool(grib),
            current_nc=bool(current_nc),
            wave_nc=bool(wave_nc),
        )
        return wind, current, wave
    raise ValueError("no wind source: use --uniform-wind, --wind-nc, or --grib")


def _progress(iso: int, points: int, eta: float) -> None:
    print(f"isochrone {iso}: {points} points", file=sys.stderr)


# route 子命令：读取配置/数据 → 计算 → 写出结果。
def cmd_route(args: argparse.Namespace) -> int:
    cfg = load_config(args.config) if args.config else {}

    start_value = args.start if args.start is not None else _cfg(cfg, "start")
    end_value = args.end if args.end is not None else _cfg(cfg, "end")
    if start_value is None or end_value is None:
        raise ValueError("start and end are required (CLI or config)")
    start_lat, start_lon = _point(start_value)
    end_lat, end_lon = _point(end_value)

    time_value = args.start_time if args.start_time is not None else _cfg(cfg, "start_time")
    if time_value is None:
        raise ValueError("start_time is required (CLI or config)")
    start_time = _as_time(time_value)

    polar_path = args.polar if args.polar is not None else _cfg(cfg, "polar")
    if not polar_path:
        raise ValueError("polar file is required (--polar or config)")
    efficiency = args.polar_efficiency
    if efficiency is None:
        efficiency = _cfg(cfg, "polar_efficiency", 100.0)
    polar = Polar.load(os.path.expanduser(polar_path), coeff=float(efficiency) / 100.0)
    trace(
        "cmd_route",
        start=(start_lat, start_lon),
        end=(end_lat, end_lon),
        start_time=start_time,
        polar=polar_path,
        efficiency=efficiency,
    )

    wind, current, wave = _make_fields(args, cfg)

    coast_path = args.coast_geojson or _cfg(cfg, "coast_geojson")
    barrier_path = args.barrier_geojson or _cfg(cfg, "barrier_geojson")
    coast = load_geojson_obstacles(os.path.expanduser(coast_path)) if coast_path else NullObstacle()
    barriers = load_geojson_obstacles(os.path.expanduser(barrier_path)) if barrier_path else NullObstacle()

    params = _make_params(args, cfg)
    params.start_time = start_time

    router = IsochroneRouter(
        params,
        polar,
        wind,
        start_lon,
        start_lat,
        end_lon,
        end_lat,
        current=current,
        wave=wave,
        coast=coast,
        barriers=barriers,
        progress=_progress if args.progress else None,
    )
    result = router.compute()

    out = args.out if args.out is not None else _cfg(cfg, "output", "-")
    fmt = args.format or _cfg(cfg, "format")
    if not fmt:
        if out and str(out).lower().endswith(".geojson"):
            fmt = "geojson"
        elif out and str(out).lower().endswith(".csv"):
            fmt = "csv"
        else:
            fmt = "json"
    write_result(
        result,
        out,
        fmt,
        params=params,
        start=(start_lat, start_lon),
        arrival=(end_lat, end_lon),
    )

    if not args.quiet:
        status = "arrived" if result.arrived else "NOT arrived"
        print(
            f"{status}: {len(result.points)} points, {result.isochrones} isochrones, final_eta={result.final_eta:.0f}",
            file=sys.stderr,
        )
        for warning in result.warnings:
            print(f"warning: {warning}", file=sys.stderr)

    if not result.points:
        return 4
    return 0 if result.arrived else 3


# validate 子命令：打印风/流/浪/极曲线的元数据。
def cmd_validate(args: argparse.Namespace) -> int:
    trace(
        "cmd_validate",
        wind_nc=bool(getattr(args, "wind_nc", None)),
        grib=bool(getattr(args, "grib", None)),
        uniform=bool(getattr(args, "uniform_wind", None)),
        polar=bool(getattr(args, "polar", None)),
    )
    payload: dict[str, Any] = {}
    try:
        wind, current, wave = _make_fields(args, {})
        payload["wind"] = describe_field(wind)
        if current is not None:
            payload["current"] = describe_field(current)
        if wave is not None:
            payload["wave"] = describe_field(wave)
    except ValueError as exc:
        if not args.polar:
            raise
        payload["wind_error"] = str(exc)
    if args.polar:
        polar = Polar.load(os.path.expanduser(args.polar))
        payload["polar"] = polar_info(polar)
    print(json.dumps(payload, ensure_ascii=False, indent=2))
    return 0


# polar-info 子命令：打印极曲线表元数据。
def cmd_polar_info(args: argparse.Namespace) -> int:
    polar = Polar.load(os.path.expanduser(args.polar))
    print(json.dumps(polar_info(polar), ensure_ascii=False, indent=2))
    return 0


# 构建 argparse 子命令：route / validate / polar-info。
def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="qtvlm-route",
        description="CLI-first Python reimplementation of qtVlm isochrone routing",
    )
    parser.add_argument("--version", action="version", version=f"%(prog)s {__version__}")

    sub = parser.add_subparsers(dest="command", required=True)

    route = sub.add_parser("route", help="compute an isochrone route")
    route.add_argument("--config", help="TOML or JSON configuration file")
    route.add_argument("--wind-nc", action="append", help="ec_1p NetCDF wind file/glob/dir (repeatable)")
    route.add_argument("--current-nc", action="append", help="smoc NetCDF current file/glob/dir")
    route.add_argument("--wave-nc", action="append", help="wave NetCDF file/glob/dir")
    route.add_argument("--grib", action="append", help="GRIB wind file (requires cfgrib)")
    route.add_argument("--uniform-wind", help="synthetic wind SPEED,DIR (for tests/demos)")
    route.add_argument("--uniform-current", help="synthetic current SPEED,DIR")
    route.add_argument("--polar", help="polar CSV/POL file")
    route.add_argument("--polar-efficiency", type=float, help="polar efficiency %% (default 100)")
    route.add_argument("--start", help="start LAT,LON")
    route.add_argument("--end", help="arrival LAT,LON")
    route.add_argument("--start-time", help="UTC ISO-8601 start time")
    route.add_argument("--coast-geojson", help="coastline GeoJSON (LineString/Polygon)")
    route.add_argument("--barrier-geojson", help="barrier GeoJSON (LineString)")
    route.add_argument("--out", help="output path, or - for stdout")
    route.add_argument("--format", choices=["json", "geojson", "csv"], help="output format")

    route.add_argument("--angle-range", type=float, default=None)
    route.add_argument("--angle-step", type=float, default=None)
    route.add_argument("--time-step-less24", type=float, default=None)
    route.add_argument("--time-step-more24", type=float, default=None)
    route.add_argument("--explo", type=int, default=None)
    route.add_argument("--max-isochrones", type=int, default=None)
    route.add_argument("--vac-len", type=float, default=None)
    route.add_argument("--max-pres", type=float, default=None)
    route.add_argument("--min-pres", type=float, default=None)
    route.add_argument("--max-portant", type=float, default=None)
    route.add_argument("--min-portant", type=float, default=None)
    route.add_argument("--max-wave-height", type=float, default=None)
    route.add_argument("--prune-wake-angle", type=float, default=None)
    route.add_argument("--speed-loss-on-tack", type=float, default=None)
    route.add_argument("--no-route-module", dest="use_route_module", action="store_false", default=None)
    route.add_argument("--no-converge", dest="use_converge", action="store_false", default=None)
    route.add_argument("--no-coast-check", dest="check_coast", action="store_false", default=None)
    route.add_argument("--no-line-check", dest="check_line", action="store_false", default=None)
    route.add_argument("--no-shape-iso", dest="use_shape_iso", action="store_false", default=None)
    route.add_argument("--no-prune-wake", dest="prune_wake_angle", action="store_const", const=0.0, default=None)
    route.add_argument("--quiet", action="store_true")
    route.add_argument("--verbose", action="store_true")
    route.add_argument("--progress", action="store_true")

    validate = sub.add_parser("validate", help="inspect input data")
    validate.add_argument("--wind-nc", action="append")
    validate.add_argument("--current-nc", action="append")
    validate.add_argument("--wave-nc", action="append")
    validate.add_argument("--grib", action="append")
    validate.add_argument("--uniform-wind")
    validate.add_argument("--polar")

    polar = sub.add_parser("polar-info", help="print polar table metadata")
    polar.add_argument("--polar", required=True)

    return parser


# CLI 主入口；参数/数据错误统一转成退出码 2。
def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    try:
        if args.command == "route":
            return cmd_route(args)
        if args.command == "validate":
            return cmd_validate(args)
        if args.command == "polar-info":
            return cmd_polar_info(args)
        parser.error(f"unknown command: {args.command}")
        return 2
    except (ValueError, FileNotFoundError, RuntimeError, KeyError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
