"""路由参数，默认值对应 qtVlm 3.4 的 ROUTAGE 构造函数。"""

from __future__ import annotations

from dataclasses import asdict, dataclass, fields
from typing import Any, Mapping

from .debug import trace


@dataclass
class RoutageParams:
    # 航向扇与时间步
    angle_range: float = 180.0
    angle_step: float = 3.0
    time_step_less24: float = 30.0  # 分钟
    time_step_more24: float = 60.0  # 分钟
    explo: int = 40

    # 算法开关
    use_route_module: bool = True
    use_converge: bool = True
    check_coast: bool = True
    check_line: bool = True
    visible_only: bool = False  # CLI 没有视口，固定为 False
    use_shape_iso: bool = True
    routage_ortho: bool = True
    speed_loss_on_tack: float = 1.0
    # qtVlm 只要任一候选被拒就重试全扇区；密集扇区下代价很高。
    # CLI 默认仅在全部候选被拒时重试；需要严格对齐时设为 True。
    hole_mode_any_rejection: bool = False

    # 限制
    max_pres: float = 70.0
    max_portant: float = 70.0
    min_pres: float = 0.0
    min_portant: float = 0.0
    max_wave_height: float = 100.0  # >=100 关闭浪高检查
    prune_wake_angle: float = 30.0

    # 运行控制
    max_isochrones: int = 3000
    vac_len: float = 300.0  # 秒
    start_time: float = 0.0  # UTC 时间戳（秒）
    is_pivot: bool = False

    @property
    def effective_angle_range(self) -> float:
        """实际使用的扇区总张角（>=180 钳到 179）。"""
        if self.angle_range >= 180.0:
            return 179.0
        return max(1.0, self.angle_range)

    @property
    def effective_angle_step(self) -> float:
        """实际使用的扇区步长（下限 3°）。"""
        return max(3.0, self.angle_step)

    @classmethod
    def from_mapping(cls, data: Mapping[str, Any]) -> "RoutageParams":
        """由字典构造参数，忽略未知键并做字符串类型转换。

        参数：
          data: 配置字典。
        返回：
          RoutageParams。
        """
        known = {f.name: f.type for f in fields(cls)}
        kwargs: dict[str, Any] = {}
        for key, value in data.items():
            if key not in known:
                continue
            # 对字符串配置做尽力而为的类型转换。
            if isinstance(value, str):
                if value.lower() in ("true", "yes", "on"):
                    value = True
                elif value.lower() in ("false", "no", "off"):
                    value = False
                else:
                    try:
                        value = float(value)
                    except ValueError:
                        pass
            kwargs[key] = value
        params = cls(**kwargs)
        trace(
            "params.from_mapping",
            fields=len(kwargs),
            angle_range=params.angle_range,
            time_step_less24=params.time_step_less24,
            time_step_more24=params.time_step_more24,
            use_route_module=params.use_route_module,
        )
        return params

    def to_dict(self) -> dict[str, Any]:
        """转为可序列化字典（输出 params 快照）。"""
        return asdict(self)
