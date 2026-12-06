"""推进模型(propulsion model)：帆船极曲线与商船速度模型。

统一接口让路由主循环只依赖 ``PropulsionModel``，不区分船型。
支持：
- 帆船极曲线(polar)
- 常数服务航速(constant service speed)
- 速度-功率曲线(speed-power curve)
- 气象阻力修正(weather factor)，可叠加在常数/速度-功率模型上
"""

from __future__ import annotations

import bisect
import csv
import itertools
import os
from typing import Any, Mapping, Protocol, Sequence

from .debug import trace
from .polar import Polar


def _clamp(value: float, lo: float, hi: float) -> float:
    return lo if value < lo else hi if value > hi else value


def _as_float(value: Any, name: str) -> float:
    try:
        return float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"invalid {name}: {value!r}") from exc


def cubic_power_curve(
    reference_speed: float,
    reference_power: float,
    max_speed: float,
) -> list[list[float]]:
    """用经验三次方律生成速度-功率曲线。

    采用 P(v) = P_ref * (v / V_ref)^3，要求提供参考点
    ``(reference_speed, reference_power)``，否则绝对功率无意义。

    参数：
      reference_speed: 参考航速（节）。
      reference_power: 参考航速对应的功率（kW）。
      max_speed: 最大航速（节），用于补全曲线端点。
    返回：
      list[list[float]]，[[航速, 功率], ...]。
    """
    if reference_speed <= 0.0 or reference_power <= 0.0 or max_speed <= 0.0:
        raise ValueError("cubic curve needs positive reference_speed, reference_power, max_speed")

    vmax = max(float(max_speed), float(reference_speed))
    fractions = (0.5, 0.75, 1.0, 1.25, 1.5)
    speeds = {round(reference_speed * fraction, 6) for fraction in fractions}
    speeds.add(round(vmax, 6))
    points = []
    for speed in sorted(v for v in speeds if 0.0 < v <= vmax * 1.000001):
        power = reference_power * (speed / reference_speed) ** 3
        points.append([round(speed, 6), round(power, 6)])
    return points


class PropulsionModel(Protocol):
    """推进模型统一接口。"""

    max_speed: float
    is_sail: bool

    def speed(
        self,
        tws: float,
        twa: float,
        *,
        wave_height: float | None = None,
        wave_dir: float | None = None,
        heading: float | None = None,
    ) -> float:
        """返回船体相对水的速度（节）；海流由路由单独叠加。"""
        ...

    def bvmg_up(self, tws: float) -> float:
        """上风最佳 VMG 角（度）。"""
        ...

    def bvmg_down(self, tws: float) -> float:
        """下风最佳 VMG 角（度）。"""
        ...

    def describe(self) -> dict:
        """返回用于 JSON 输出的模型元数据。"""
        ...


class SailPolarModel:
    """帆船极曲线适配器：包装现有 ``Polar``，保持原行为。"""

    def __init__(self, polar: Polar) -> None:
        self.polar = polar
        self.max_speed = float(polar.max_speed)
        self.is_sail = True

    def speed(self, tws: float, twa: float, *, wave_height=None, wave_dir=None, heading=None) -> float:
        return self.polar.speed(tws, twa)

    def bvmg_up(self, tws: float) -> float:
        return self.polar.bvmg_up(tws)

    def bvmg_down(self, tws: float) -> float:
        return self.polar.bvmg_down(tws)

    def describe(self) -> dict:
        return {
            "type": "sail_polar",
            "is_sail": True,
            "max_speed": self.max_speed,
            "polar": self.polar.name,
        }


class ConstantSpeedModel:
    """常数服务航速模型。"""

    def __init__(self, service_speed: float, max_speed: float) -> None:
        """初始化常数服务航速模型。

        参数:
        - service_speed: 服务航速（节），船在正常航行时的速度。
        - max_speed: 最大航速（节），船在极限情况下的最大速度。

        返回:
        - None
        """
        self.service_speed = float(service_speed)
        self.max_speed = float(max_speed)
        if self.service_speed <= 0.0 or self.max_speed <= 0.0:
            raise ValueError("service_speed and max_speed must be positive")
        self.is_sail = False

    def speed(self, tws: float, twa: float, *, wave_height=None, wave_dir=None, heading=None) -> float:
        """返回船体相对水的速度（节）；海流由路由单独叠加。

        参数:
        - tws: 风速（节）
        - twa: 风向（度）
        - wave_height: 波高（米）
        - wave_dir: 波向（度）
        - heading: 船向（度）

        返回:
        - float，船体相对水的速度（节）
        """
        return min(self.service_speed, self.max_speed)

    def bvmg_up(self, tws: float) -> float:
        """上风最佳 VMG 角（度）。"""
        return 0.0

    def bvmg_down(self, tws: float) -> float:
        """下风最佳 VMG 角（度）。"""
        return 180.0

    def describe(self) -> dict:
        """返回模型元数据。

        返回:
        - dict，模型元数据

        说明：
        - type含义为模型类型，constant表示常数服务航速模型。
        - is_sail含义为是否为帆船模型，False表示为商船模型。
        - service_speed: 服务航速（节），船在正常航行时的速度。
        - max_speed: 最大航速（节），船在极限情况下的最大速度。
        """
        return {
            "type": "constant",
            "is_sail": False,
            "service_speed": self.service_speed,
            "max_speed": self.max_speed,
        }


class SpeedPowerModel:
    """速度-功率曲线模型：由主机功率/服务航速得到静水航速。"""

    def __init__(
        self,
        *,
        max_speed: float,
        power_curve: Sequence[Sequence[float]],
        service_speed: float | None = None,
        mode: str = "service",
        max_power: float | None = None,
        sea_margin: float = 0.0,
        min_speed: float = 0.0,
        power_curve_source: str = "explicit",
    ) -> None:
        """初始化速度-功率曲线模型。

        参数:
        - max_speed: 最大航速（节），船在极限情况下的最大速度。
        - power_curve: 功率曲线，列表，每个元素为[速度（节）, 功率（千瓦）]。
        - service_speed: 服务航速（节），船在正常航行时的速度。
        - mode: 模式，service表示服务航速模式，power表示功率模式。
        - max_power: 最大功率（千瓦），船在极限情况下的最大功率。
        - sea_margin: 海况裕度，0.0-0.9，表示海况对航速的修正比例。
        - min_speed: 最小航速（节），船在极限情况下的最小速度。

        返回:
        - None
        """
        points = []
        for item in power_curve:
            if len(item) != 2:
                raise ValueError(f"power_curve item must be [speed, power], got {item!r}")
            speed = _as_float(item[0], "speed")
            power = _as_float(item[1], "power")
            if speed <= 0.0 or power <= 0.0:
                raise ValueError("power_curve speed/power must be positive")
            points.append((speed, power))
        points.sort(key=lambda item: item[0])
        if len(points) < 2:
            raise ValueError("power_curve needs at least two points")
        for left, right in zip(points, points[1:]):
            if right[1] < left[1]:
                raise ValueError("power_curve power must be non-decreasing with speed")

        self.power_curve = points
        self.power_curve_source = power_curve_source
        self.max_speed = float(max_speed)
        self.service_speed = float(service_speed) if service_speed is not None else points[-1][0]
        self.mode = mode.lower()
        self.max_power = float(max_power) if max_power is not None else points[-1][1]
        self.sea_margin = _clamp(float(sea_margin), 0.0, 0.9)
        self.min_speed = max(0.0, float(min_speed))
        self.is_sail = False
        if self.max_speed <= 0.0:
            raise ValueError("max_speed must be positive")
        if self.mode not in {"service", "power"}:
            raise ValueError("mode must be 'service' or 'power'")

    def _speed_at_power(self, power: float) -> float:
        """按功率在曲线上反查静水航速。"""
        points = sorted(self.power_curve, key=lambda item: item[1])
        if power <= points[0][1]:
            return points[0][0]
        if power >= points[-1][1]:
            return points[-1][0]
        for left, right in zip(points, points[1:]):
            if left[1] <= power <= right[1]:
                ratio = (power - left[1]) / (right[1] - left[1])
                return left[0] + ratio * (right[0] - left[0])
        return points[-1][0]

    def calm_speed(self) -> float:
        """返回静水航速（含海况裕度，不含气象修正）。"""
        if self.mode == "service":
            base = self.service_speed
        else:
            base = self._speed_at_power(min(self.max_power, self.power_curve[-1][1]))
        base *= 1.0 - self.sea_margin
        return _clamp(base, self.min_speed, self.max_speed)

    def speed(self, tws: float, twa: float, *, wave_height=None, wave_dir=None, heading=None) -> float:
        return self.calm_speed()

    def bvmg_up(self, tws: float) -> float:
        return 0.0

    def bvmg_down(self, tws: float) -> float:
        return 180.0

    def describe(self) -> dict:
        return {
            "type": "speed_power",
            "is_sail": False,
            "mode": self.mode,
            "service_speed": self.service_speed,
            "max_speed": self.max_speed,
            "sea_margin": self.sea_margin,
            "max_power": self.max_power,
            "power_curve_source": self.power_curve_source,
            "power_curve": self.power_curve,
        }


_AXIS_ALIASES = {
    "tws": ("tws", "tws_kn", "tws_knot", "wind_speed", "windspeed"),
    "twa": ("twa", "twa_deg", "twa_degree"),
    "wave_height": ("wave_height", "wave_height_m", "waveheight", "swh"),
    "wave_rel": ("wave_rel", "wave_rel_deg", "relative_wave_dir", "wave_rel_dir"),
    "wave_dir": ("wave_dir", "wave_dir_deg", "wave_direction"),
}
_FACTOR_ALIASES = ("factor", "speed_factor", "factor_speed")


class WeatherFactorModel:
    """气象阻力修正表：按风、浪、相对浪向返回速度修正系数。"""

    def __init__(
        self,
        rows: Sequence[Mapping[str, float]],
        axes: Sequence[str],
        *,
        factor_min: float = 0.3,
        factor_max: float = 1.1,
        source: str = "",
    ) -> None:
        """初始化气象阻力修正表。

        参数:
        - rows: 修正表，列表，每个元素为[风速（节）, 风向（度）, 波高（米）, 相对浪向（度）, 修正系数]。
        - axes: 修正表的轴，列表，每个元素为风速（节）, 风向（度）, 波高（米）, 相对浪向（度）。
        - factor_min: 修正系数最小值，0.3-1.1，表示修正系数的最小值。
        - factor_max: 修正系数最大值，0.3-1.1，表示修正系数的最大值。
        - source: 修正表的来源，字符串，表示修正表的文件路径。

        返回:
        - None
        """
        self.rows = list(rows)
        self.axes = list(axes)
        self.factor_min = float(factor_min)
        self.factor_max = float(factor_max)
        self.source = source
        self._axis_values = {axis: sorted({float(row[axis]) for row in self.rows}) for axis in self.axes}
        self._factor_map = {tuple(float(row[axis]) for axis in self.axes): float(row["factor"]) for row in self.rows}
        trace("WeatherFactorModel", source=source, rows=len(self.rows), axes=self.axes)

    @classmethod
    def load(cls, path: str, *, factor_min: float = 0.3, factor_max: float = 1.1) -> "WeatherFactorModel":
        """从 CSV 读取修正表。
        参数：
        - path: 修正表的文件路径。
        - factor_min: 修正系数最小值，0.3-1.1，表示修正系数的最小值。
        - factor_max: 修正系数最大值，0.3-1.1，表示修正系数的最大值。

        返回:
        - WeatherFactorModel，气象阻力修正表。
        """
        rows: list[dict[str, float]] = []
        axes: set[str] = set()
        with open(path, "r", encoding="utf-8-sig", newline="") as handle:
            reader = csv.DictReader(handle)
            for raw in reader:
                record = {str(key).strip().lower(): value for key, value in raw.items() if key}
                factor_key = next((key for key in _FACTOR_ALIASES if key in record), None)
                if factor_key is None:
                    raise ValueError(f"weather table missing factor column: {path}")
                row = {"factor": _as_float(record[factor_key], "factor")}
                for axis, aliases in _AXIS_ALIASES.items():
                    key = next((name for name in aliases if name in record), None)
                    if key is not None:
                        row[axis] = _as_float(record[key], axis)
                        axes.add(axis)
                rows.append(row)
        if not rows:
            raise ValueError(f"weather table is empty: {path}")
        for row in rows:
            missing = axes - set(row)
            if missing:
                raise ValueError(f"weather table row missing axes {sorted(missing)}: {path}")
        return cls(rows, sorted(axes), factor_min=factor_min, factor_max=factor_max, source=path)

    def _interpolate(self, query: Mapping[str, float]) -> float | None:
        """插值计算修正系数。"""
        options: list[list[tuple[int, float]]] = []
        for axis in self.axes:
            values = self._axis_values[axis]
            value = _clamp(float(query[axis]), values[0], values[-1])
            if len(values) == 1:
                options.append([(0, 1.0)])
                continue
            index = bisect.bisect_left(values, value)
            if index < len(values) and values[index] == value:
                options.append([(index, 1.0)])
                continue
            left = max(0, index - 1)
            right = min(len(values) - 1, index)
            span = values[right] - values[left]
            weight = 0.0 if span <= 0 else (value - values[left]) / span
            options.append([(left, 1.0 - weight), (right, weight)])

        numerator = 0.0
        denominator = 0.0
        for combination in itertools.product(*options):
            key = tuple(self._axis_values[axis][index] for axis, (index, _) in zip(self.axes, combination))
            factor = self._factor_map.get(key)
            if factor is None:
                continue
            weight = 1.0
            for _, part in combination:
                weight *= part
            numerator += factor * weight
            denominator += weight
        if denominator <= 0.0:
            return None
        return numerator / denominator

    def factor(
        self,
        tws: float,
        twa: float,
        *,
        wave_height: float | None = None,
        wave_dir: float | None = None,
        heading: float | None = None,
    ) -> float:
        """返回速度修正系数；缺少必需输入时返回 1.0。

        参数：
        - tws: 风速（节）
        - twa: 风向（度）
        - wave_height: 波高（米）
        - wave_dir: 波向（度）
        - heading: 船向（度）

        返回:
        - float，速度修正系数，0.3-1.1，表示速度修正系数的最小值和最大值。
        """
        query = {
            "tws": float(tws),
            "twa": abs(float(twa)),
            "wave_height": wave_height,
            "wave_dir": wave_dir,
        }
        if "wave_rel" in self.axes:
            if wave_dir is None or heading is None:
                return 1.0
            query["wave_rel"] = abs((float(wave_dir) - float(heading) + 180.0) % 360.0 - 180.0)
        query_float: dict[str, float] = {}
        for axis in self.axes:
            value = query.get(axis)
            if value is None:
                return 1.0
            query_float[axis] = float(value)
        value = self._interpolate(query_float)
        if value is None:
            return 1.0
        return _clamp(value, self.factor_min, self.factor_max)

    def describe(self) -> dict:
        return {
            "type": "table",
            "table": self.source,
            "axes": self.axes,
            "factor_min": self.factor_min,
            "factor_max": self.factor_max,
        }


class WeatherAdjustedModel:
    """把气象修正叠加到任意商船静水速度模型上。"""

    def __init__(self, base: PropulsionModel, weather: WeatherFactorModel) -> None:
        """初始化气象阻力修正叠加到任意商船静水速度模型上。

        参数:
        - base: 基础速度模型，PropulsionModel。
        - weather: 气象阻力修正表，WeatherFactorModel。

        返回:
        - None
        """
        if base.is_sail:
            raise ValueError("weather adjustment is only supported for motor ships")
        self.base = base
        self.weather = weather
        self.max_speed = base.max_speed
        self.is_sail = False

    def speed(self, tws: float, twa: float, *, wave_height=None, wave_dir=None, heading=None) -> float:
        """ """
        # 返回速度修正系数
        factor = self.weather.factor(tws, twa, wave_height=wave_height, wave_dir=wave_dir, heading=heading)
        #
        base_speed = self.base.speed(tws, twa, wave_height=wave_height, wave_dir=wave_dir, heading=heading)
        return _clamp(base_speed * factor, 0.0, self.max_speed)

    def bvmg_up(self, tws: float) -> float:
        """ """
        return 0.0

    def bvmg_down(self, tws: float) -> float:
        return 180.0

    def describe(self) -> dict:
        return {
            "type": "weather_adjusted",
            "is_sail": False,
            "max_speed": self.max_speed,
            "base": self.base.describe(),
            "weather": self.weather.describe(),
        }


def create_propulsion(config: Mapping[str, Any]) -> PropulsionModel:
    """根据配置创建推进模型。

    参数：
      config: ``[propulsion]`` 配置字典。
    返回：
      PropulsionModel。
    """
    cfg = dict(config or {})
    kind = str(cfg.get("type", "sail_polar")).lower()
    weather_cfg = cfg.get("weather") or {}
    weather_type = str(weather_cfg.get("type", "none")).lower()

    if kind == "sail_polar":
        if weather_type not in {"none", ""}:
            raise ValueError("weather adjustment is not supported for sail_polar")
        path = cfg.get("polar") or cfg.get("polar_path")
        if not path:
            raise ValueError("sail_polar requires 'polar' path")
        efficiency = _as_float(cfg.get("polar_efficiency", 100.0), "polar_efficiency")
        polar = Polar.load(os.path.expanduser(str(path)), coeff=efficiency / 100.0)
        return SailPolarModel(polar)

    if kind == "constant":
        service_speed = cfg.get("service_speed")
        max_speed = cfg.get("max_speed")
        if service_speed is None or max_speed is None:
            raise ValueError("constant ship model requires service_speed and max_speed")
        base: PropulsionModel = ConstantSpeedModel(
            _as_float(service_speed, "service_speed"),
            _as_float(max_speed, "max_speed"),
        )
    elif kind == "speed_power":
        max_speed = cfg.get("max_speed")
        if max_speed is None:
            raise ValueError("speed_power ship model requires explicit max_speed")
        max_speed_f = _as_float(max_speed, "max_speed")
        curve = cfg.get("power_curve")
        curve_source = "explicit"

        # 没有实测曲线时，用 P ∝ V^3 经验曲线；必须有参考点。
        if isinstance(curve, str):
            if curve.lower() != "cubic":
                raise ValueError(f"unknown power_curve: {curve}")
            curve = None
        if curve is None:
            reference_speed = cfg.get("reference_speed") or cfg.get("service_speed") or max_speed
            reference_power = cfg.get("reference_power") or cfg.get("max_power")
            if reference_speed is None or reference_power is None:
                raise ValueError(
                    "speed_power requires power_curve, or power_curve='cubic' with reference_speed and reference_power"
                )
            curve = cubic_power_curve(
                _as_float(reference_speed, "reference_speed"),
                _as_float(reference_power, "reference_power"),
                max_speed_f,
            )
            curve_source = "cubic"
        if not isinstance(curve, (list, tuple)) or len(curve) < 2:
            raise ValueError("speed_power requires power_curve with at least two points")
        base = SpeedPowerModel(
            max_speed=max_speed_f,
            power_curve=curve,
            service_speed=_as_float(cfg["service_speed"], "service_speed")
            if cfg.get("service_speed") is not None
            else None,
            mode=str(cfg.get("mode", "service")),
            max_power=_as_float(cfg["max_power"], "max_power") if cfg.get("max_power") is not None else None,
            sea_margin=_as_float(cfg.get("sea_margin", 0.0), "sea_margin"),
            min_speed=_as_float(cfg.get("min_speed", 0.0), "min_speed"),
            power_curve_source=curve_source,
        )
    else:
        raise ValueError(f"unknown propulsion type: {kind}")

    if weather_type in {"none", ""}:
        return base
    if weather_type != "table":
        raise ValueError(f"unknown weather type: {weather_type}")
    table = weather_cfg.get("table") or weather_cfg.get("path")
    if not table:
        raise ValueError("weather table requires 'table' path")
    weather = WeatherFactorModel.load(
        os.path.expanduser(str(table)),
        factor_min=_as_float(weather_cfg.get("factor_min", 0.3), "factor_min"),
        factor_max=_as_float(weather_cfg.get("factor_max", 1.1), "factor_max"),
    )
    return WeatherAdjustedModel(base, weather)
