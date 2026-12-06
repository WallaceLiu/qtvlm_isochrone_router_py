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
from .propulsion import create_propulsion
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
    """说明：解析 ``"A,B"`` 形式的字符串为两个浮点数。

    参数：
      text: str，形如 ``"speed,direction"`` 的逗号分隔字符串。
    返回：
      tuple[float, float]：解析出的两个浮点数。
    """
    parts = [p.strip() for p in str(text).split(",")]
    if len(parts) != 2:
        raise ValueError(f"expected A,B, got {text!r}")
    return float(parts[0]), float(parts[1])


# 解析 LAT,LON 字符串或 [lat, lon]，返回 (lat, lon)。
def _point(value: Any) -> Tuple[float, float]:
    """说明：把 ``"LAT,LON"`` 字符串或 ``[lat, lon]`` 序列解析为坐标点。

    参数：
      value: Any，``"LAT,LON"`` 字符串或长度为 2 的 ``[lat, lon]`` 序列。
    返回：
      tuple[float, float]：``(lat, lon)``，单位为度。
    """
    if isinstance(value, str):
        return parse_lat_lon(value)
    if isinstance(value, (list, tuple)) and len(value) == 2:
        return float(value[0]), float(value[1])
    raise ValueError(f"invalid point: {value!r}")


# 接受 ISO-8601 字符串或数字 epoch，统一为 epoch 秒。
def _as_time(value: Any) -> float:
    """说明：把 ISO-8601 时间字符串或数字 epoch 统一为 epoch 秒。

    参数：
      value: Any，ISO-8601 字符串或表示 epoch 秒的 int/float。
    返回：
      float：epoch 秒。
    """
    if isinstance(value, (int, float)):
        return float(value)
    return parse_time(str(value))


# 展开文件/目录/通配符，去重并保持顺序。
def _expand_paths(values: Any) -> List[str]:
    """说明：展开文件、目录（取其中 ``*.nc``）和通配符，去重并保持顺序。

    参数：
      values: Any，``None``、单个路径字符串或路径字符串列表。
    返回：
      list[str]：展开后的路径列表，已去重且保持原有顺序。
    """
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
    """说明：读取配置字典中的键，键缺省时返回默认值。

    参数：
      cfg: dict，配置字典。
      key: str，配置键名。
      default: Any，键不存在时的默认值，缺省为 ``None``。
    返回：
      Any：配置值或 ``default``。
    """
    return cfg.get(key, default)


# 合并配置文件与 CLI 参数，生成 RoutageParams（CLI 优先）。
def _make_params(args: argparse.Namespace, cfg: dict) -> RoutageParams:
    """说明：合并 ``[params]`` 段、配置顶层键和 CLI 参数，生成路由参数。

    参数：
      args: argparse.Namespace，已解析的命令行参数。
      cfg: dict，配置文件内容。
    返回：
      RoutageParams：路由参数；CLI 中非 ``None`` 的值优先于配置。
    """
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
    """说明：按 CLI/配置选择风源，并可选叠加真实海流与海浪数据。

    风源优先级：``uniform_wind``（合成风）→ ``wind_nc``（EC NetCDF）→ ``grib``（GRIB）。
    海流来自 ``current_nc``（smoc NetCDF），海浪来自 ``wave_nc``（浪高）
    与 ``wave_direction_nc``（浪向，可选）。

    参数：
      args: argparse.Namespace，已解析的命令行参数。
      cfg: dict，配置文件内容，可为空。
    返回：
      tuple[WindField, WindField | None, ScalarGrid | None]：
      依次为风场、海流场（无则 ``None``）、海浪标量场（无则 ``None``）。
    """
    # current、wave、wave direction 从 NetCDF 文件中读取
    wave_value = cfg.get("wave")
    wave_cfg: dict[str, Any] = wave_value if isinstance(wave_value, dict) else {}
    current_nc = getattr(args, "current_nc", None) or _cfg(cfg, "current_nc")
    wave_nc = (
        getattr(args, "wave_nc", None) or _cfg(cfg, "wave_nc") or wave_cfg.get("height_nc") or wave_cfg.get("height")
    )
    wave_direction_nc = (
        getattr(args, "wave_direction_nc", None)
        or _cfg(cfg, "wave_direction_nc")
        or wave_cfg.get("direction_nc")
        or wave_cfg.get("direction")
    )
    current: WindField | None = None
    wave: Any = None

    uniform = getattr(args, "uniform_wind", None) or _cfg(cfg, "uniform_wind")
    if uniform:
        speed, direction = _pair(uniform)
        current_value = getattr(args, "uniform_current", None) or _cfg(cfg, "uniform_current")
        cs, cd = _pair(current_value) if current_value else (0.0, 0.0)
        field = UniformWind(speed, direction, cs, cd)
        # current 从 smoc 文件中读取
        if current_nc:
            current = load_smoc_current(_expand_paths(current_nc))
        elif cs > 0.0:
            current = field
        else:
            current = None
        # wave 从 wave 文件中读取
        wave = (
            load_wave(
                _expand_paths(wave_nc),
                direction_paths=_expand_paths(wave_direction_nc) if wave_direction_nc else None,
            )
            if wave_nc
            else None
        )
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
        wave = (
            load_wave(
                _expand_paths(wave_nc),
                direction_paths=_expand_paths(wave_direction_nc) if wave_direction_nc else None,
            )
            if wave_nc
            else None
        )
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
        wave = (
            load_wave(
                _expand_paths(wave_nc),
                direction_paths=_expand_paths(wave_direction_nc) if wave_direction_nc else None,
            )
            if wave_nc
            else None
        )
        trace(
            "make_fields",
            wind="grib",
            grib=bool(grib),
            current_nc=bool(current_nc),
            wave_nc=bool(wave_nc),
        )
        return wind, current, wave
    raise ValueError("no wind source: use --uniform-wind, --wind-nc, or --grib")


# 选择推进模型：帆船极曲线、商船常数/速度-功率，可叠加气象修正。
def _make_propulsion(args: argparse.Namespace, cfg: dict):
    """说明：按 CLI/配置选择推进模型，优先船型配置，其次极曲线。

    船型配置来自 ``--ship-config`` 文件或配置文件的 ``[propulsion]`` 段；
    ``--ship-model`` 覆盖配置中的 ``type``，``--ship-weather-table`` 附加气象修正表；
    均未提供时回退到 ``--polar`` 帆船极曲线模型。

    参数：
      args: argparse.Namespace，已解析的命令行参数。
      cfg: dict，配置文件内容。
    返回：
      PropulsionModel：由 :func:`create_propulsion` 创建的推进模型。
    """
    ship_cfg = None
    ship_config_path = getattr(args, "ship_config", None)
    if ship_config_path:
        raw = load_config(os.path.expanduser(ship_config_path))
        ship_cfg = raw.get("propulsion", raw)
    elif isinstance(cfg.get("propulsion"), dict):
        ship_cfg = cfg["propulsion"]

    ship_model = getattr(args, "ship_model", None)
    if ship_model:
        ship_cfg = dict(ship_cfg or {})
        ship_cfg["type"] = ship_model

    weather_table = getattr(args, "ship_weather_table", None)
    if weather_table:
        if not ship_cfg:
            raise ValueError("--ship-weather-table requires a cargo ship config")
        ship_cfg = dict(ship_cfg)
        weather = dict(ship_cfg.get("weather") or {})
        weather["type"] = "table"
        weather["table"] = weather_table
        ship_cfg["weather"] = weather

    polar_path = getattr(args, "polar", None) or _cfg(cfg, "polar")
    efficiency = getattr(args, "polar_efficiency", None)
    if efficiency is None:
        efficiency = _cfg(cfg, "polar_efficiency", 100.0)

    if ship_cfg:
        kind = str(ship_cfg.get("type", "sail_polar")).lower()
        if kind == "sail_polar":
            if polar_path:
                ship_cfg["polar"] = polar_path
            ship_cfg.setdefault("polar_efficiency", efficiency)
        elif polar_path:
            raise ValueError("--polar cannot be combined with a cargo ship model")
        return create_propulsion(ship_cfg)

    if polar_path:
        return create_propulsion(
            {
                "type": "sail_polar",
                "polar": polar_path,
                "polar_efficiency": efficiency,
            }
        )
    raise ValueError("polar or ship model is required (--polar / --ship-model / --ship-config)")


def _progress(iso: int, points: int, eta: float) -> None:
    """说明：路由进度回调，把当前等时线信息写到标准错误。

    参数：
      iso: int，当前等时线序号。
      points: int，当前等时线的候选点数。
      eta: float，该等时线的预计到达时间（epoch 秒）。
    返回：
      None。
    """
    print(f"isochrone {iso}: {points} points", file=sys.stderr)


# route 子命令：读取配置/数据 → 计算 → 写出结果。
def cmd_route(args: argparse.Namespace) -> int:
    """说明：route 子命令，解析配置与输入数据、计算等时线路由并写出结果。

    参数：
      args: argparse.Namespace，已解析的 route 子命令参数。
    返回：
      int：退出码，0 到达，2 参数/数据错误，3 未到达，4 无路径点。
    """
    cfg = load_config(args.config) if args.config else {}
    # ship-config 中的 [wave] 也可用于浪高/浪向路径
    if getattr(args, "ship_config", None):
        ship_raw = load_config(os.path.expanduser(args.ship_config))
        wave_cfg = ship_raw.get("wave")
        if isinstance(wave_cfg, dict) and not isinstance(cfg.get("wave"), dict):
            cfg = dict(cfg)
            cfg["wave"] = wave_cfg
    # 起始点 (LAT,LON) 和终点 (LAT,LON)
    start_value = args.start if args.start is not None else _cfg(cfg, "start")
    end_value = args.end if args.end is not None else _cfg(cfg, "end")
    if start_value is None or end_value is None:
        raise ValueError("start and end are required (CLI or config)")
    start_lat, start_lon = _point(start_value)
    end_lat, end_lon = _point(end_value)
    # 起始时间
    time_value = args.start_time if args.start_time is not None else _cfg(cfg, "start_time")
    if time_value is None:
        raise ValueError("start_time is required (CLI or config)")
    start_time = _as_time(time_value)
    # 推进模型：帆船极曲线或商船速度模型
    propulsion = _make_propulsion(args, cfg)
    trace(
        "cmd_route",
        start=(start_lat, start_lon),
        end=(end_lat, end_lon),
        start_time=start_time,
        propulsion=propulsion.describe(),
    )

    # 加载风源、海流、海浪
    wind, current, wave = _make_fields(args, cfg)

    # 加载海岸线、障碍物
    coast_path = args.coast_geojson or _cfg(cfg, "coast_geojson")
    barrier_path = args.barrier_geojson or _cfg(cfg, "barrier_geojson")
    coast = load_geojson_obstacles(os.path.expanduser(coast_path)) if coast_path else NullObstacle()
    barriers = load_geojson_obstacles(os.path.expanduser(barrier_path)) if barrier_path else NullObstacle()

    # 合并配置文件与 CLI 参数，生成 RoutageParams
    params = _make_params(args, cfg)
    params.start_time = start_time

    # 创建路由器
    router = IsochroneRouter(
        params,
        None,
        wind,
        start_lon,
        start_lat,
        end_lon,
        end_lat,
        propulsion=propulsion,
        current=current,
        wave=wave,
        coast=coast,
        barriers=barriers,
        progress=_progress if args.progress else None,
    )
    result = router.compute()

    # 写出结果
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
        propulsion=propulsion.describe(),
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
    """说明：validate 子命令，打印风、海流、海浪、极曲线等输入数据的元数据。

    参数：
      args: argparse.Namespace，已解析的 validate 子命令参数。
    返回：
      int：退出码，成功为 0；无风源且未提供极曲线时抛出 ``ValueError``。
    """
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
    """说明：polar-info 子命令，以 JSON 打印极曲线表元数据。

    参数：
      args: argparse.Namespace，已解析的 polar-info 子命令参数（含 ``polar``）。
    返回：
      int：退出码，成功为 0。
    """
    polar = Polar.load(os.path.expanduser(args.polar))
    print(json.dumps(polar_info(polar), ensure_ascii=False, indent=2))
    return 0


# 构建 argparse 子命令：route / validate / polar-info。
def build_parser() -> argparse.ArgumentParser:
    """说明：构建带 route、validate、polar-info 三个子命令的参数解析器。

    参数：
      无。
    返回：
      argparse.ArgumentParser：配置完成的命令行解析器。
    """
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
    route.add_argument("--wave-direction-nc", action="append", help="wave direction NetCDF file/glob/dir")
    route.add_argument("--grib", action="append", help="GRIB wind file (requires cfgrib)")
    route.add_argument("--uniform-wind", help="synthetic wind SPEED,DIR (for tests/demos)")
    route.add_argument("--uniform-current", help="synthetic current SPEED,DIR")
    route.add_argument("--polar", help="polar CSV/POL file")
    route.add_argument("--polar-efficiency", type=float, help="polar efficiency %% (default 100)")
    route.add_argument(
        "--ship-model",
        choices=["constant", "speed_power", "sail_polar"],
        help="propulsion model; cargo models require --ship-config or config [propulsion]",
    )
    route.add_argument("--ship-config", help="ship propulsion TOML/JSON config")
    route.add_argument("--ship-weather-table", help="weather factor CSV for cargo ship")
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
    validate.add_argument("--wave-direction-nc", action="append")
    validate.add_argument("--grib", action="append")
    validate.add_argument("--uniform-wind")
    validate.add_argument("--polar")

    polar = sub.add_parser("polar-info", help="print polar table metadata")
    polar.add_argument("--polar", required=True)

    return parser


# CLI 主入口；参数/数据错误统一转成退出码 2。
def main(argv: Optional[Sequence[str]] = None) -> int:
    """说明：CLI 主入口，分发子命令并把参数/数据错误统一转换为退出码 2。

    参数：
      argv: Optional[Sequence[str]]，命令行参数；``None`` 时由 argparse 读取 ``sys.argv``。
    返回：
      int：子命令返回的退出码，或参数/数据错误时的 2。
    """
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
