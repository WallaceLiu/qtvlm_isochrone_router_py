"""qtVlm 等时线路由的 Python 实现（命令行优先，无 Qt/GUI 依赖）。

对外入口：
- ``IsochroneRouter``：构造后调用 ``compute()`` 计算路径；
- ``Polar`` / ``RoutageParams`` / ``VlmPoint`` / ``RouteResult``：核心数据；
- 命令行入口 ``qtvlm_router.cli:main``（安装后为 ``qtvlm-route``）。

算法说明见 ``docs/isochrone-routing-analysis.md``，用法见 ``README.md``。
"""

from .angles import a180, a360, wrap180
from .geo import calculate_sum_vect, dest_point, great_circle
from .model import Isochrone, RouteResult, VlmPoint
from .params import RoutageParams
from .polar import Polar
from .propulsion import (
    ConstantSpeedModel,
    PropulsionModel,
    SailPolarModel,
    SpeedPowerModel,
    WeatherAdjustedModel,
    WeatherFactorModel,
    create_propulsion,
)
from .router import IsochroneRouter

__all__ = [
    "a180",
    "a360",
    "wrap180",
    "calculate_sum_vect",
    "dest_point",
    "great_circle",
    "Isochrone",
    "RouteResult",
    "VlmPoint",
    "RoutageParams",
    "Polar",
    "PropulsionModel",
    "SailPolarModel",
    "ConstantSpeedModel",
    "SpeedPowerModel",
    "WeatherFactorModel",
    "WeatherAdjustedModel",
    "create_propulsion",
    "IsochroneRouter",
]

__version__ = "0.1.0"
