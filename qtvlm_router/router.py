"""等时线天气路由器。

对应 qtVlm ``ROUTAGE`` 的快速模型 + VAC route module。公开 API 很小：
构造 ``IsochroneRouter`` 后调用 ``compute()``。

本模块坐标统一为 ``(lon, lat)`` 度；风/流方向为来向（度）；速度单位为
节；距离单位为海里；时间使用 UTC epoch 秒。
"""

from __future__ import annotations

import math
from typing import Callable, List, Optional, Sequence, Tuple

from .angles import a360, my_diff_angle, wrap180
from .debug import trace
from .geo import calculate_sum_vect, dest_point, great_circle
from .geometry import (
    convex_hull,
    extend_ray,
    orientation,
    point_in_polygon,
    point_in_triangle,
    point_polyline_distance,
    segments_intersect,
    vector_angle,
)
from .model import Isochrone, RouteResult, VlmPoint
from .obstacles import NullObstacle, ObstacleSet
from .params import RoutageParams
from .polar import Polar
from .projection import Projection
from .propulsion import PropulsionModel, SailPolarModel
from .wind import WindField

Point = Tuple[float, float]
ProgressCallback = Callable[[int, int, float], None]


class IsochroneRouter:
    """等时线天气路由器。

    构造后调用 ``compute()``；核心参数见 ``RoutageParams`` 与 README。
    """

    def __init__(
        self,
        params: RoutageParams,
        polar: Optional[Polar],
        wind: WindField,
        start_lon: float,
        start_lat: float,
        arrival_lon: float,
        arrival_lat: float,
        *,
        propulsion: Optional[PropulsionModel] = None,
        current: Optional[WindField] = None,
        wave: Optional[WindField] = None,
        coast: Optional[ObstacleSet] = None,
        barriers: Optional[ObstacleSet] = None,
        projection: Optional[Projection] = None,
        progress: Optional[ProgressCallback] = None,
    ) -> None:
        """初始化路由器。

        参数：
          params: 路由参数。
          polar: 极曲线。
          wind: 风场；current/wave 省略时复用该对象。
          start_lon/start_lat/arrival_lon/arrival_lat: 起终点。
          current/wave/coast/barriers/projection/progress: 可选数据与回调。
        """
        if propulsion is None:
            if polar is None:
                raise ValueError("polar or propulsion is required")
            propulsion = SailPolarModel(polar)
        self.params = params
        self.propulsion = propulsion
        self.polar = polar
        self.wind = wind
        self.current_field = current or wind
        self.wave_field = wave or wind
        self.coast = coast or NullObstacle()
        self.barriers = barriers or NullObstacle()
        self.projection = projection or Projection.from_route(start_lon, start_lat, arrival_lon, arrival_lat)
        self.progress = progress

        self.start_lon = float(start_lon)
        self.start_lat = float(start_lat)
        self.arrival_lon = float(arrival_lon)
        self.arrival_lat = float(arrival_lat)
        self._initial_dist = great_circle(self.start_lon, self.start_lat, self.arrival_lon, self.arrival_lat)[0]
        self._min_dist = float("inf")
        self._arrival_screen = self.projection.project(self.arrival_lon, self.arrival_lat)
        self._start_screen = self.projection.project(self.start_lon, self.start_lat)

    # ------------------------------------------------------------------ public
    # 主循环：逐条等时线向前扩张，直到到达或触发停止条件。
    def compute(self) -> RouteResult:
        """执行等时线路由主循环。

        返回：
          RouteResult：路径点、最终 ETA、是否到达、等时线数量与警告。
        """
        p = self.params
        if self.propulsion is None or self.wind is None:
            raise ValueError("propulsion and wind field are required")
        if self._initial_dist <= 1e-9:
            start = self._make_start()
            return RouteResult([start], start.eta, True, 1, [])

        angle_range = p.effective_angle_range
        angle_step = p.effective_angle_step
        start = self._make_start()
        trace(
            "compute.start",
            start=(round(self.start_lon, 4), round(self.start_lat, 4)),
            arrival=(round(self.arrival_lon, 4), round(self.arrival_lat, 4)),
            eta=start.eta,
            angle_range=angle_range,
            angle_step=angle_step,
            max_isochrones=p.max_isochrones,
        )
        isochrones: List[Isochrone] = [Isochrone([start], start.eta, 0)]
        eta = start.eta
        warnings: List[str] = []
        shape_poly: Optional[List[Point]] = None
        shape_polyline: List[Point] = [(start.x, start.y)]

        for nb_iso in range(1, max(1, p.max_isochrones) + 1):
            prev = isochrones[-1]

            # 1. 父点预扫描：采样风/流，更新到起点/终点距离和 minDist。
            live: List[Tuple[int, VlmPoint]] = []
            min_dist = float("inf")
            for idx, parent in enumerate(prev.points):
                if parent.is_dead:
                    continue
                if not self._presample(parent):
                    parent.is_dead = True
                    continue
                parent.dist_arrival, parent.cap_arrival = great_circle(
                    parent.lon, parent.lat, self.arrival_lon, self.arrival_lat
                )
                parent.dist_start, parent.cap_start = great_circle(
                    self.start_lon, self.start_lat, parent.lon, parent.lat
                )
                parent.x, parent.y = self.projection.project(parent.lon, parent.lat)
                live.append((idx, parent))
                min_dist = min(min_dist, parent.dist_arrival)
            if not live:
                warnings.append("no live parent points")
                break
            self._min_dist = min_dist

            start_dist = start.dist_arrival
            approaching = start_dist > 0 and ((eta - start.eta) * min_dist / start_dist < 12.0 * 3600.0)
            arrival_is_closest = min_dist < start_dist
            dt = self._time_step(eta, start.eta, approaching, nb_iso)
            trace(
                "compute.iteration",
                nb_iso=nb_iso,
                eta=eta,
                live=len(live),
                min_dist=round(min_dist, 2),
                dt=dt,
                approaching=approaching,
                arrival_is_closest=arrival_is_closest,
            )

            # 若本轮 ETA 会超出风场时间范围，直接停止，避免 route module 空转。
            live = [(idx, parent) for idx, parent in live if eta + dt * 60.0 <= self.wind.max_time]
            if not live:
                warnings.append("GRIB time range exhausted")
                break

            # 2. 候选生成：为每个存活父点生成航向扇并推进。
            temp: List[VlmPoint] = []
            has_touch_coast = False
            for idx, parent in live:
                full_range, step = self._fan_params(parent, arrival_is_closest, angle_range, angle_step)
                caps = self._calculate_caps(parent, step, full_range)
                cands, rejected = self._generate(parent, idx, prev, caps, dt, shape_poly)
                if (
                    rejected
                    and not parent.not_simplificable
                    and (step > 1.0 or full_range < 179.0)
                    and (not cands or p.hole_mode_any_rejection)
                ):
                    # 洞模式：该父点被拒后改用 1°/179° 的密集全扇区重试。
                    parent.not_simplificable = True
                    has_touch_coast = True
                    cands, _ = self._generate(
                        parent,
                        idx,
                        prev,
                        self._calculate_caps(parent, 1.0, 179.0),
                        dt,
                        shape_poly,
                    )
                temp.extend(cands)
            trace(
                "compute.candidates",
                nb_iso=nb_iso,
                candidates=len(temp),
                has_touch_coast=has_touch_coast,
            )
            if not temp:
                warnings.append(f"no candidates at isochrone {nb_iso}")
                break

            # 3. 清理管线：顺序不能调换（折叠→形状→尾流→抽稀→平滑）。
            if nb_iso > 0:
                temp = self._remove_crossed_segments(temp)
                if not temp:
                    warnings.append("all candidates removed by crossed-segment pruning")
                    break
                temp = self._check_iso_crossing(temp, shape_poly)
                if not temp:
                    warnings.append("all candidates removed by shape pruning")
                    break
                if arrival_is_closest and p.prune_wake_angle >= 1.0:
                    temp = self._prune_wake(temp, prev)
                    if not temp:
                        warnings.append("all candidates removed by wake pruning")
                        break

            limit = int(angle_range / angle_step) + int(p.explo)
            if has_touch_coast:
                limit = int(limit * 1.5)
            if len(temp) > limit:
                temp = self._epuration(temp, int((len(temp) - limit) * 0.5))

            temp = self._smooth(temp)
            trace("compute.cleanup", nb_iso=nb_iso, points=len(temp), limit=limit)

            # 4. route module：用 VAC 积分把候选修正到恰好一个时间步。
            if p.use_route_module and temp:
                temp = self._route_module(temp, dt)
                if not temp:
                    warnings.append("all candidates removed by route module")
                    break
                # 修正后位置改变，重新计算到上一等时线的 distIso。
                if shape_polyline:
                    for pt in temp:
                        pt.dist_iso = point_polyline_distance((pt.x, pt.y), shape_polyline)

            if len(temp) > limit:
                temp = self._epuration(temp, len(temp) - limit)
            trace("compute.route_module", nb_iso=nb_iso, points=len(temp), limit=limit)
            if not temp:
                warnings.append("empty isochrone after cleanup")
                break

            # 5. 构建新等时线：设置 ETA/isoIndex，标记 broken 段。
            new_eta = eta + dt * 60.0
            for n, pt in enumerate(temp):
                pt.iso_index = n
                pt.eta = new_eta
                pt.x, pt.y = self.projection.project(pt.lon, pt.lat)
            self._mark_broken(temp)
            new_iso = Isochrone(temp, new_eta, nb_iso)
            isochrones.append(new_iso)
            eta = new_eta
            shape_polyline = [(pt.x, pt.y) for pt in temp]
            shape_poly = self._shape_poly(isochrones) if p.use_shape_iso else None
            trace(
                "compute.new_isochrone",
                nb_iso=nb_iso,
                points=len(temp),
                eta=eta,
                shape_poly=(len(shape_poly) if shape_poly else 0),
            )

            if self.progress is not None:
                self.progress(nb_iso, len(temp), eta)

            # 6. 到达测试：半径内、直线无阻挡且一个时间步内可达。
            best, best_time = self._arrival_check(new_iso, dt)
            trace(
                "compute.arrival",
                nb_iso=nb_iso,
                arrived=best is not None,
                final_eta=(best.eta + best_time if best is not None else None),
            )
            if best is not None:
                final_eta = best.eta + best_time
                return RouteResult(
                    self._reconstruct(best, final_eta, arrived=True),
                    final_eta,
                    True,
                    len(isochrones),
                    warnings,
                )

            if eta > self.wind.max_time:
                warnings.append("GRIB time range exhausted")
                break
            if nb_iso >= p.max_isochrones:
                warnings.append(f"isochrone limit {p.max_isochrones} reached")
                break

        # 未到达：返回最后一条等时线上距终点最近的点的路径。
        last = isochrones[-1]
        if last.points:
            closest = min(
                last.points,
                key=lambda q: great_circle(q.lon, q.lat, self.arrival_lon, self.arrival_lat)[0],
            )
            warnings.append("arrival not reached")
            trace("compute.finished", arrived=False, isochrones=len(isochrones), final_eta=last.eta)
            return RouteResult(
                self._reconstruct(closest, last.eta, arrived=False),
                last.eta,
                False,
                len(isochrones),
                warnings,
            )
        return RouteResult([], start.eta, False, len(isochrones), warnings)

    # --------------------------------------------------------------- start-up
    def _make_start(self) -> VlmPoint:
        """构造起点：ETA = 开始时间 + 一个 VAC（pivot 除外）。"""
        start_eta = self.params.start_time + (0.0 if self.params.is_pivot else self.params.vac_len)
        pt = VlmPoint(
            lon=self.start_lon,
            lat=self.start_lat,
            eta=start_eta,
            is_start=True,
            wind_speed=0.0,
            wind_angle=0.0,
        )
        pt.dist_arrival, pt.cap_arrival = great_circle(
            self.start_lon, self.start_lat, self.arrival_lon, self.arrival_lat
        )
        pt.dist_start = 0.0
        pt.cap_start = 0.0
        pt.x, pt.y = self.projection.project(self.start_lon, self.start_lat)
        return pt

    # 父点预扫描：采样风/流并写回父点，失败则淘汰该点。
    def _presample(self, point: VlmPoint) -> bool:
        """采样父点位置的风/流，成功则写回并返回 True；失败返回 False。

        参数：
          point: VlmPoint，待采样的父点。
        返回：
          bool，是否成功采样。
        """
        work_eta = point.eta
        if work_eta > self.wind.max_time:
            trace("presample.fail", lon=point.lon, lat=point.lat, eta=work_eta, reason="time_range")
            return False
        wind = self.wind.sample(point.lon, point.lat, work_eta)
        if wind is None:
            trace("presample.fail", lon=point.lon, lat=point.lat, eta=work_eta, reason="wind")
            return False
        ws, wa = wind
        cs, ca = -1.0, 0.0
        current = self._current(point.lon, point.lat, work_eta)
        if current is not None and current[0] > 0.0:
            cs, ca = current
            ws, wa = calculate_sum_vect(wa, ws, ca, cs)
        point.wind_speed = ws
        point.wind_angle = wa
        point.current_speed = cs
        point.current_angle = ca
        return True

    def _current(self, lon: float, lat: float, t: float):
        """采样海流，兼容独立海流场与合成风场。"""
        value = self.current_field.current(lon, lat, t)
        if value is None and self.current_field is not self.wind:
            value = self.current_field.sample(lon, lat, t)
        return value

    def _wave_values(self, lon: float, lat: float, t: float):
        """采样浪高与浪向；浪向不可用时返回 None。"""
        wave_height = self.wave_field.wave_at(lon, lat, t)
        direction_fn = getattr(self.wave_field, "wave_dir_at", None)
        wave_dir = direction_fn(lon, lat, t) if direction_fn is not None else None
        return wave_height, wave_dir

    # 计算本轮时间步（分钟）：24 小时内/接近终点用较小时步；首圈扣除一个 VAC。
    def _time_step(self, eta: float, start_eta: float, approaching: bool, nb_iso: int) -> float:
        """计算本轮时间步（分钟）。

        参数：
          eta: 当前等时线 ETA（epoch 秒）。
          start_eta: 起点 ETA。
          approaching: 是否接近终点。
          nb_iso: 当前等时线序号（首圈为 1）。
        返回：
          float，时间步（分钟）。
        """
        p = self.params
        if abs(p.time_step_less24 - p.time_step_more24) < 1e-12:
            return max(1.0, p.time_step_less24)
        if approaching or (eta - start_eta) <= 24.0 * 3600.0:
            step = p.time_step_less24
        else:
            step = p.time_step_more24
        if not p.is_pivot and nb_iso == 1:
            step -= p.vac_len / 60.0
        return max(1.0, step)

    # ------------------------------------------------------------------- fan
    # 生成航向扇：以到终点方位为中心，从 +半角 递减到 -半角。
    def _calculate_caps(self, parent: VlmPoint, step: float, full_range: float) -> List[float]:
        """生成以到终点方位为中心的航向扇。

        参数：
          parent: 父点。
          step: 航向步长（度）。
          full_range: 扇区总张角（度）。
        返回：
          list[float]，从 +半角 递减到 -半角 的航向列表。
        """
        caps: List[float] = []
        half = max(0.0, full_range / 2.0)
        step = max(1e-6, step)
        cc = 0.0
        while True:
            if cc > half:
                cc = half
            caps.append(a360(parent.cap_arrival - cc))
            if cc != 0.0:
                caps.insert(0, a360(parent.cap_arrival + cc))
            if cc >= half:
                break
            cc += step
        trace(
            "calculate_caps",
            lon=round(parent.lon, 4),
            lat=round(parent.lat, 4),
            center=round(parent.cap_arrival, 2),
            range=round(full_range, 2),
            step=round(step, 2),
            count=len(caps),
        )
        return caps

    # 接近终点时对数收窄扇区；直线被海岸/障碍阻断时保持全扇区。
    def _fan_params(
        self, parent: VlmPoint, arrival_is_closest: bool, angle_range: float, angle_step: float
    ) -> Tuple[float, float]:
        """计算本轮扇区范围与步长。

        参数：
          parent: 父点。
          arrival_is_closest: 是否已接近终点。
          angle_range/angle_step: 参数上限。
        返回：
          (full_range, step)，单位度。
        """
        p = self.params
        if p.use_converge and arrival_is_closest and self._min_dist > 0.0:
            if not self._line_clear((parent.lon, parent.lat), (self.arrival_lon, self.arrival_lat)):
                full_range = angle_range
            else:
                ratio = max(parent.dist_arrival, 1e-9) / max(self._min_dist, 1e-9)
                full_range = max(
                    angle_range / 2.0,
                    min(angle_range, angle_range / (1.0 + math.log(2.0 * ratio))),
                )
            step = max(
                angle_step / 2.0,
                full_range / max(angle_range / angle_step, 1e-9),
            )
            step = max(3.0, step)
            return full_range, step
        return angle_range, max(3.0, angle_step)

    # -------------------------------------------------------------- candidate
    # 对一个父点生成全部候选；记录是否发生拒绝以触发洞模式。
    def _generate(
        self,
        parent: VlmPoint,
        idx: int,
        prev: Isochrone,
        caps: Sequence[float],
        dt: float,
        shape_poly: Optional[Sequence[Point]],
    ):
        """为一个父点生成全部候选。

        参数：
          parent/idx/prev: 父点、索引、上一等时线。
          caps: 航向列表。
          dt: 时间步（分钟）。
          shape_poly: 凸包。
        返回：
          (候选列表, 是否有候选被拒)。
        """
        out: List[VlmPoint] = []
        rejected = False
        for cap in caps:
            pt = self._advance(parent, cap, dt, prev, idx, shape_poly)
            if pt is None:
                rejected = True
            else:
                out.append(pt)
        trace(
            "generate",
            parent=(round(parent.lon, 4), round(parent.lat, 4)),
            caps=len(caps),
            accepted=len(out),
            rejected=rejected,
        )
        return out, rejected

    # 快速模型：内部走两个时间步（位置前瞻），但等时线 ETA 只记一步。
    def _advance(
        self, parent: VlmPoint, cap: float, dt: float, prev: Isochrone, idx: int, shape_poly: Optional[Sequence[Point]]
    ) -> Optional[VlmPoint]:
        """快速模型推进：两个子步的前瞻计算。

        参数：
          parent: 父点。
          cap: 请求航向（度）。
          dt: 时间步（分钟）。
          prev: 上一条等时线。
          idx: 父点在上一等时线中的索引。
          shape_poly: 已扫过区域凸包，可为 None。
        返回：
          VlmPoint 或 None（被过滤/失败）。
        """
        lon, lat = parent.lon, parent.lat
        ws, wa = parent.wind_speed, parent.wind_angle
        cs, ca = parent.current_speed, parent.current_angle
        eta1 = parent.eta + dt * 60.0
        wave_height, wave_dir = self._wave_values(parent.lon, parent.lat, parent.eta)
        cog = cap
        sog = 0.0

        # 快速模型走两个子步（对应 findPointThreaded 的前瞻）。
        for sub in (0, 1):
            twa = wrap180(cap - wa)
            bs = self._polar_speed(
                ws,
                twa,
                wave_height=wave_height,
                wave_dir=wave_dir,
                heading=cap,
            )
            if cs > 0.0:
                sog, cog = calculate_sum_vect(cap, bs, a360(ca + 180.0), cs)
            else:
                sog, cog = bs, cap
            dist = sog * dt / 60.0
            if dist <= 0.0:
                return None
            lat, lon = dest_point(lat, lon, cog, dist)
            eta1 = parent.eta + dt * 60.0
            if sub == 0:
                # 第一步后重采样风/流，并与父点值取平均供第二步使用。
                nw = self.wind.sample(lon, lat, eta1)
                if nw is None:
                    return None
                nws, nwa = nw
                if cs > 0.0:
                    nc = self._current(lon, lat, eta1)
                    if nc is not None and nc[0] > 0.0:
                        ncs, nca = nc
                        combined_ws, combined_wa = calculate_sum_vect(nwa, nws, nca, ncs)
                        ws = (ws + combined_ws) / 2.0
                        wa = a360((wa + combined_wa) / 2.0)
                        cs = (cs + ncs) / 2.0
                        ca = a360((ca + nca) / 2.0)
                    else:
                        ws = (ws + nws) / 2.0
                        wa = a360((wa + nwa) / 2.0)
                else:
                    ws = (ws + nws) / 2.0
                    wa = a360((wa + nwa) / 2.0)

        if abs(lat) >= 89.9:
            return None

        pt = VlmPoint(
            lon=lon,
            lat=lat,
            eta=parent.eta + dt * 60.0,
            origin=parent,
            origin_nb=idx,
            requested_cap=cap,
            wind_speed=ws,
            wind_angle=wa,
            current_speed=cs,
            current_angle=ca,
            speed=sog,
        )
        pt.dist_origin, pt.cap_origin = great_circle(parent.lon, parent.lat, lon, lat)
        pt.dist_start, pt.cap_start = great_circle(self.start_lon, self.start_lat, lon, lat)
        pt.dist_arrival, pt.cap_arrival = great_circle(lon, lat, self.arrival_lon, self.arrival_lat)
        pt.x, pt.y = self.projection.project(lon, lat)

        if parent.is_start:
            pt.dist_iso = math.hypot(pt.x - parent.x, pt.y - parent.y)
        else:
            pt.dist_iso = point_polyline_distance((pt.x, pt.y), [(q.x, q.y) for q in prev.points])

        # 三角形方向剪枝所需的父点邻点。
        if abs(wrap180(cap - parent.cap_arrival)) < 60.0:
            if idx > 0:
                m1 = prev.points[idx - 1]
                pt.x_m1, pt.y_m1 = m1.x, m1.y
            if idx + 1 < len(prev.points):
                p1 = prev.points[idx + 1]
                pt.x_p1, pt.y_p1 = p1.x, p1.y

        if not parent.is_broken:
            if pt.x_m1 < 1e4 and idx > 0:
                m1 = prev.points[idx - 1]
                if orientation((parent.x, parent.y), (pt.x, pt.y), (m1.x, m1.y)) == -1:
                    return None
            if pt.x_p1 < 1e4 and idx + 1 < len(prev.points):
                p1 = prev.points[idx + 1]
                if orientation((parent.x, parent.y), (pt.x, pt.y), (p1.x, p1.y)) == 1:
                    return None

        if shape_poly is not None and not parent.is_start and point_in_polygon((pt.x, pt.y), shape_poly):
            return None

        if not self._limits_ok(pt):
            return None
        if not self._line_clear((parent.lon, parent.lat), (lon, lat)):
            return None
        return pt

    # 极曲线限速：顶风/顺风超过最佳 VMG 角时按 cos 比例缩放速度。
    def _polar_speed(
        self,
        ws: float,
        twa: float,
        *,
        wave_height: Optional[float] = None,
        wave_dir: Optional[float] = None,
        heading: Optional[float] = None,
    ) -> float:
        """按推进模型计算船速；帆船保留 BVMG 限角，商船直接查模型。"""
        if not self.propulsion.is_sail:
            return self.propulsion.speed(
                ws,
                twa,
                wave_height=wave_height,
                wave_dir=wave_dir,
                heading=heading,
            )

        limit = self.propulsion.bvmg_up(ws)
        abs_twa = abs(twa)
        cos_twa = math.cos(math.radians(abs_twa))
        if abs_twa < limit and abs(abs_twa - 90.0) > 1e-9:
            if abs(cos_twa) < 1e-9:
                return self.propulsion.speed(ws, twa)
            cos_limit = math.cos(math.radians(limit))
            return self.propulsion.speed(ws, limit) * abs(cos_limit / cos_twa)
        limit = self.propulsion.bvmg_down(ws)
        if abs_twa > limit and abs(abs_twa - 90.0) > 1e-9:
            if abs(cos_twa) < 1e-9:
                return self.propulsion.speed(ws, twa)
            cos_limit = math.cos(math.radians(limit))
            return self.propulsion.speed(ws, limit) * abs(cos_limit / cos_twa)
        return self.propulsion.speed(ws, twa)

    # 风速/浪高限制；twa<=90 为上风半区，>=90 为下风半区。
    def _limits_ok(self, pt: VlmPoint) -> bool:
        """检查风速/浪高限制。

        参数：
          pt: 候选点。
        返回：
          bool，是否通过限制。
        """
        p = self.params
        twa = abs(wrap180(pt.cap_origin - pt.wind_angle))
        ws = pt.wind_speed
        if twa <= 90.0 and (ws > p.max_pres or ws < p.min_pres):
            return False
        if twa >= 90.0 and (ws > p.max_portant or ws < p.min_portant):
            return False
        if p.max_wave_height < 100.0:
            wave = self.wave_field.wave_at(pt.lon, pt.lat, pt.eta)
            if wave is not None and wave > p.max_wave_height:
                return False
        return True

    # 海岸线/障碍检查；任一开启且相交则返回 False。
    def _line_clear(self, a: Point, b: Point) -> bool:
        """海岸线/障碍检查；任一开启且相交则返回 False。"""
        if self.params.check_coast and self.coast.crosses(a[0], a[1], b[0], b[1]):
            return False
        if self.params.check_line and self.barriers.crosses(a[0], a[1], b[0], b[1]):
            return False
        return True

    # --------------------------------------------------------------- cleanup
    # 去掉相邻候选的折叠/自交，按准则从大到小逐点删除。
    def _remove_crossed_segments(self, points: List[VlmPoint]) -> List[VlmPoint]:
        """删除相邻候选形成的折叠/自交。

        参数：
          points: 候选点列表。
        返回：
          list[VlmPoint]，清理后的列表。
        """
        pts = list(points)
        max_speed = self.propulsion.max_speed
        max_dt = max(self.params.time_step_less24, self.params.time_step_more24)
        mid_lat = (self.start_lat + self.arrival_lat) / 2.0
        max_dist_px = max_speed * 2.0 * max_dt / 60.0 * self.projection.px_per_nm(mid_lat)

        while len(pts) >= 2:
            best_idx = -1
            best_crit = -1.0
            for i in range(len(pts) - 1):
                crit = self._pair_criterion(pts[i], pts[i + 1], max_dist_px)
                if crit > best_crit:
                    best_crit = crit
                    best_idx = i
            if best_idx < 0 or best_crit < 180.0:
                break
            p1, p2 = pts[best_idx], pts[best_idx + 1]
            remove_idx = best_idx if p1.dist_iso <= p2.dist_iso else best_idx + 1
            pts.pop(remove_idx)
        return pts

    # 计算相邻点对的折叠准则；>=180 表示需要删除。
    def _pair_criterion(self, p1: VlmPoint, p2: VlmPoint, max_dist_px: float) -> float:
        """计算相邻点对的折叠准则；>=180 表示需要删除。"""
        o1, o2 = p1.origin, p2.origin
        ax, ay = self._arrival_screen
        l1 = math.hypot(p1.x - ax, p1.y - ay)
        l2 = math.hypot(p2.x - ax, p2.y - ay)
        b1 = math.degrees(math.atan2(p1.y - ay, p1.x - ax))
        b2 = math.degrees(math.atan2(p2.y - ay, p2.x - ax))
        angle = abs(wrap180(b1 - b2))

        different = False
        if o1 is not o2:
            if angle > 60.0 or abs(l1 - l2) > max_dist_px:
                if (
                    o1 is None
                    or o2 is None
                    or not segments_intersect((o1.x, o1.y), (p1.x, p1.y), (o2.x, o2.y), (p2.x, p2.y))
                ):
                    different = True
            if o1 is not None and o1.is_broken and o1 is not o2:
                if o2 is None or not segments_intersect((o1.x, o1.y), (p1.x, p1.y), (o2.x, o2.y), (p2.x, p2.y)):
                    different = True
        if different:
            return 0.0

        if o1 is o2 and o1 is not None:
            mx, my = o1.x, o1.y
        elif o1 is not None and o2 is not None:
            mx, my = (o1.x + o2.x) / 2.0, (o1.y + o2.y) / 2.0
        else:
            return 0.0

        v1 = (p1.x - mx, p1.y - my)
        v2 = (p2.x - mx, p2.y - my)
        cross = v1[0] * v2[1] - v1[1] * v2[0]
        dot = v1[0] * v2[0] + v1[1] * v2[1]
        criterion = math.degrees(math.atan2(cross, dot)) % 360.0
        if o1 is o2:
            # 同一父点的相邻扇区点是正常展开，不是折叠；取小角。
            return min(criterion, 360.0 - criterion)
        return criterion

    # 丢弃落入已扫过形状或与上一等时线相交的候选。
    def _check_iso_crossing(self, points: List[VlmPoint], shape_poly: Optional[Sequence[Point]]) -> List[VlmPoint]:
        """丢弃落入已扫过区域或与上一等时线相交的候选。"""
        if not shape_poly:
            return points
        out: List[VlmPoint] = []
        for pt in points:
            if point_in_polygon((pt.x, pt.y), shape_poly):
                continue
            if pt.origin is not None and pt.origin.is_broken:
                a = (pt.origin.x, pt.origin.y)
                b = (pt.x, pt.y)
                sx = a[0] + (b[0] - a[0]) * 0.01
                sy = a[1] + (b[1] - a[1]) * 0.01
                if self._segment_crosses_polygon((sx, sy), b, shape_poly):
                    continue
            out.append(pt)
        return out

    @staticmethod
    def _segment_crosses_polygon(a: Point, b: Point, poly: Sequence[Point]) -> bool:
        """判断线段是否与多边形任一边相交。"""
        for i in range(len(poly)):
            c = poly[i]
            d = poly[(i + 1) % len(poly)]
            if segments_intersect(a, b, c, d):
                return True
        return False

    # 尾流剪枝：删除被更早等时线遮挡、明显不可能更优的点（楔形做了对称化）。
    def _prune_wake(self, points: List[VlmPoint], prev: Isochrone) -> List[VlmPoint]:
        """尾流剪枝：删除被更早等时线遮挡、明显不可能更优的点。"""
        angle = self.params.prune_wake_angle
        if angle < 1.0:
            return points
        ax, ay = self._arrival_screen
        out: List[VlmPoint] = []
        for pt in points:
            remove = False
            if pt.origin is not None and not pt.origin.is_broken:
                l2 = math.hypot(pt.x - ax, pt.y - ay)
                if l2 > 0.0:
                    for m in prev.points:
                        if m.is_dead:
                            continue
                        l1 = math.hypot(m.x - ax, m.y - ay)
                        if l1 >= l2 or l1 / l2 < 0.3:
                            continue
                        base = math.atan2(m.y - ay, m.x - ax)
                        half = math.radians(angle / 2.0)
                        length = 2.0 * l2
                        p1 = (
                            m.x + length * math.cos(base + half),
                            m.y + length * math.sin(base + half),
                        )
                        p2 = (
                            m.x + length * math.cos(base - half),
                            m.y + length * math.sin(base - half),
                        )
                        if point_in_triangle((pt.x, pt.y), (m.x, m.y), p1, p2):
                            if self.params.check_coast or self.params.check_line:
                                if self._line_clear((m.lon, m.lat), (pt.lon, pt.lat)):
                                    remove = True
                            else:
                                remove = True
                            if remove:
                                break
            if not remove:
                out.append(pt)
        return out

    # 抽稀：按分界线左右分侧，平衡两侧删除数量后分别处理。
    def _epuration(self, points: List[VlmPoint], to_remove: int) -> List[VlmPoint]:
        """按左右分侧平衡抽稀候选点。

        参数：
          points: 候选点列表。
          to_remove: 需要删除的点数。
        返回：
          list[VlmPoint]，抽稀后的列表。
        """
        if to_remove <= 0 or len(points) <= 2:
            return points

        if len(points) >= 3:
            xs = [p.x for p in points]
            ys = [p.y for p in points]
        else:
            return points
        minx, maxx, miny, maxy = min(xs), max(xs), min(ys), max(ys)
        center = ((minx + maxx) / 2.0, (miny + maxy) / 2.0)

        ax, ay = self._arrival_screen
        inside_bbox = minx <= ax <= maxx and miny <= ay <= maxy
        target = self._start_screen if inside_bbox else (ax, ay)
        end = extend_ray(center, target, 10.0)
        end = extend_ray(center, end, 10.0)

        right: List[VlmPoint] = []
        left: List[VlmPoint] = []
        state = "right"
        for pt in points:
            o = orientation(end, center, (pt.x, pt.y))
            if state == "right" and o == 1:
                right.append(pt)
            else:
                state = "left"
                left.append(pt)

        if not right:
            remove_right, remove_left = 0, to_remove
        elif not left:
            remove_right, remove_left = to_remove, 0
        elif len(right) == len(left):
            remove_right = remove_left = to_remove // 2
        else:
            balance = min(len(right), len(left))
            if len(right) > len(left):
                remove_right = balance + (to_remove - balance) // 2
                remove_left = to_remove - remove_right
            else:
                remove_left = balance + (to_remove - balance) // 2
                remove_right = to_remove - remove_left

        mid_lat = (self.start_lat + self.arrival_lat) / 2.0
        initial_px = max(1.0, self._initial_dist * self.projection.px_per_nm(mid_lat))
        right = self._final_epuration(right, remove_right, initial_px)
        left = self._final_epuration(left, remove_left, initial_px)
        return right + left

    # 单侧抽稀：每次删除准则最小的点，保护 broken-origin 点。
    def _final_epuration(self, points: List[VlmPoint], to_remove: int, initial_px: float) -> List[VlmPoint]:
        """单侧抽稀：每次删除准则最小的点，保护 broken-origin 点。"""
        if to_remove <= 0 or len(points) <= 2:
            return points
        if points[0].is_start or (points[0].origin is not None and points[0].origin.is_start):
            return points

        pts = list(points)
        while to_remove > 0 and len(pts) > 2:
            best_idx = 0
            best_crit = 1e18
            for i in range(len(pts) - 1):
                crit = self._final_pair_criterion(pts[i], pts[i + 1])
                if crit < best_crit:
                    best_crit = crit
                    best_idx = i
            p1, p2 = pts[best_idx], pts[best_idx + 1]
            o1, o2 = p1.origin, p2.origin
            if o1 is not None and o2 is not None and o1.is_broken != o2.is_broken:
                remove_idx = best_idx if not o1.is_broken else best_idx + 1
            else:
                remove_idx = best_idx if p1.dist_iso <= p2.dist_iso else best_idx + 1
            pts.pop(remove_idx)
            to_remove -= 1
        return pts

    @staticmethod
    def _final_pair_criterion(p1: VlmPoint, p2: VlmPoint) -> float:
        """单侧抽稀的相邻准则；祖先不同且 broken 时优先删除。"""
        o1, o2 = p1.origin, p2.origin
        if o1 is None or o2 is None:
            return 179.0
        if o1 is not o2 and (o1.is_broken or o2.is_broken):
            return 179.0
        if o1 is o2:
            mx, my = o1.x, o1.y
        else:
            mx, my = (o1.x + o2.x) / 2.0, (o1.y + o2.y) / 2.0
        v1 = (p1.x - mx, p1.y - my)
        v2 = (p2.x - mx, p2.y - my)
        return vector_angle(v1, v2)

    # 平滑：删除 distIso 局部极小且两边夹角过大的点。
    def _smooth(self, points: List[VlmPoint]) -> List[VlmPoint]:
        """平滑：删除 distIso 局部极小且两边夹角过大的点。"""
        pts = list(points)
        passes = 2  # 反向模式（10 遍）尚未实现
        for _ in range(passes):
            j = 1
            while j < len(pts) - 1:
                a, b, c = pts[j - 1], pts[j], pts[j + 1]
                if b.not_simplificable:
                    j += 1
                    continue
                d = b.dist_iso
                if d <= 0.0 or d >= a.dist_iso or d >= c.dist_iso:
                    j += 1
                    continue
                l1 = math.hypot(b.x - a.x, b.y - a.y)
                l2 = math.hypot(c.x - b.x, c.y - b.y)
                if l1 <= 5.0 * d and l2 <= 5.0 * d:
                    v1 = (a.x - b.x, a.y - b.y)
                    v2 = (c.x - b.x, c.y - b.y)
                    if vector_angle(v1, v2) <= 120.0:
                        pts.pop(j)
                        continue
                j += 1
        return pts

    # 标记与下一点之间被海岸/障碍或方向突变断开的点。
    def _mark_broken(self, points: List[VlmPoint]) -> None:
        """标记与下一点之间被海岸/障碍或方向突变断开的点。"""
        if len(points) < 2:
            return
        gaps: List[float] = []
        crossed: List[bool] = []
        for i in range(len(points) - 1):
            a, b = points[i], points[i + 1]
            gaps.append(math.hypot(b.x - a.x, b.y - a.y))
            blocked = False
            if self.params.check_coast:
                blocked = blocked or self.coast.crosses(a.lon, a.lat, b.lon, b.lat)
            if self.params.check_line:
                blocked = blocked or self.barriers.crosses(a.lon, a.lat, b.lon, b.lat)
            crossed.append(blocked)
        avg_gap = 10.0 * sum(gaps) / len(gaps) if gaps else 0.0
        for i in range(len(points) - 1):
            a, b = points[i], points[i + 1]
            if (
                crossed[i]
                or gaps[i] > avg_gap
                or abs(wrap180(b.cap_arrival - a.cap_arrival)) > 30.0
                or abs(wrap180(b.cap_start - a.cap_start)) > 30.0
                or abs(wrap180(b.cap_origin - a.cap_origin)) > 150.0
            ):
                a.is_broken = True

    # ---------------------------------------------------------- route module
    # 精确修正：用 VAC 积分把每个候选修正到恰好一个时间步。
    def _route_module(self, points: List[VlmPoint], dt: float) -> List[VlmPoint]:
        """用 VAC 积分把候选修正到恰好一个时间步。

        参数：
          points: 候选点列表。
          dt: 目标时间步（分钟）。
        返回：
          list[VlmPoint]，修正后仍存活的点。
        """
        dt_sec = dt * 60.0
        trace("route_module", points=len(points), dt=dt)
        out: List[VlmPoint] = []
        for pt in points:
            parent = pt.origin
            if parent is None:
                continue
            res = self._calculate_time_route(parent, pt.lon, pt.lat, parent.eta)
            if res is None or res[0] > 1e5:
                pt.is_dead = True
                continue

            real_time = res[0]
            if abs(real_time - dt_sec) > 1e-6:
                scale = dt_sec / max(real_time, 1e-6)
                distance = pt.dist_origin * scale
                tlat, tlon = dest_point(parent.lat, parent.lon, pt.cap_origin, distance)
                res2 = self._calculate_time_route(parent, tlon, tlat, parent.eta)
                if res2 is not None and abs(res2[0] - dt_sec) <= 1.0:
                    res = res2
                else:
                    # 牛顿法：沿父点 COG 的距离求解，使耗时落在一个时间步内。
                    x = max(0.01, distance)
                    for _ in range(20):
                        tlat, tlon = dest_point(parent.lat, parent.lon, parent.cap_origin, x)
                        r = self._calculate_time_route(parent, tlon, tlat, parent.eta)
                        if r is None:
                            break
                        y = r[0] - dt_sec
                        if abs(round(y)) == 0:
                            res = r
                            pt.found_by_newton = True
                            break
                        deriv = self._route_deriv(parent, x, dt_sec)
                        if abs(deriv) < 1e-9:
                            break
                        x = abs(x - y / deriv)
                    else:
                        res = None
                    if res is None:
                        pt.is_dead = True
                        continue

            pt.lon, pt.lat = res[1], res[2]
            pt.dist_origin, pt.cap_origin = great_circle(parent.lon, parent.lat, pt.lon, pt.lat)
            pt.dist_start, pt.cap_start = great_circle(self.start_lon, self.start_lat, pt.lon, pt.lat)
            pt.dist_arrival, pt.cap_arrival = great_circle(pt.lon, pt.lat, self.arrival_lon, self.arrival_lat)
            pt.x, pt.y = self.projection.project(pt.lon, pt.lat)
            out.append(pt)
        trace("route_module.done", points=len(out), dropped=len(points) - len(out))
        return out

    # 从父点按 VAC 步长积分到目标，返回耗时与最终位置。
    def _calculate_time_route(
        self, from_pt: VlmPoint, target_lon: float, target_lat: float, eta_start: float, limit: Optional[float] = None
    ):
        """按 VAC 步长积分到目标。

        返回 ``(相对 eta_start 的秒数, lon, lat)``；失败返回 ``None``。
        """
        vac = max(1.0, self.params.vac_len)
        lon, lat = from_pt.lon, from_pt.lat
        eta = eta_start
        ignore_tack_loss = from_pt.is_start or from_pt.origin is None
        last_twa = from_pt.wind_angle
        max_steps = 5000
        no_progress = 0

        # 每个 VAC 重新计算目标方位；上/下风限角会改变实际航向。
        for _ in range(max_steps):
            # 到达/评估用的时间上限；超限直接失败。
            if limit is not None and eta - eta_start > limit:
                return None
            wind = self.wind.sample(lon, lat, eta)
            if wind is None:
                return None
            ws, wa = wind
            cs, ca = -1.0, 0.0
            current = self._current(lon, lat, eta)
            if current is not None and current[0] > 0.0:
                cs, ca = current
                ws, wa = calculate_sum_vect(wa, ws, ca, cs)

            target_bearing = great_circle(lon, lat, target_lon, target_lat)[1]
            twa = wrap180(target_bearing - wa)
            if self.propulsion.is_sail:
                up = self.propulsion.bvmg_up(ws)
                down = self.propulsion.bvmg_down(ws)
                if abs(twa) < up:
                    twa = up
                    cap1 = a360(wa + twa)
                    cap2 = a360(wa - twa)
                    cap = cap1 if my_diff_angle(target_bearing, cap1) < my_diff_angle(target_bearing, cap2) else cap2
                elif abs(twa) > down:
                    twa = down
                    cap1 = a360(wa + twa)
                    cap2 = a360(wa - twa)
                    cap = cap1 if my_diff_angle(target_bearing, cap1) < my_diff_angle(target_bearing, cap2) else cap2
                else:
                    cap = target_bearing
                bs = self.propulsion.speed(ws, twa)
            else:
                cap = target_bearing
                wave_height, wave_dir = self._wave_values(lon, lat, eta)
                bs = self.propulsion.speed(
                    ws,
                    twa,
                    wave_height=wave_height,
                    wave_dir=wave_dir,
                    heading=cap,
                )

            if cs > 0.0:
                bs, cap = calculate_sum_vect(cap, bs, a360(ca + 180.0), cs)

            if (
                self.propulsion.is_sail
                and not ignore_tack_loss
                and self.params.speed_loss_on_tack != 1.0
                and ((twa > 0.0 and last_twa < 0.0) or (twa < 0.0 and last_twa > 0.0))
            ):
                bs *= self.params.speed_loss_on_tack
            elif self.propulsion.is_sail:
                ignore_tack_loss = False
            last_twa = twa

            # 一个 VAC 的位移：节 × 秒 / 3600 = 海里。
            dist = bs * vac / 3600.0
            if dist <= 1e-9:
                return None
            prev_remaining = great_circle(lon, lat, target_lon, target_lat)[0]
            new_lat, new_lon = dest_point(lat, lon, cap, dist)
            remaining = great_circle(new_lon, new_lat, target_lon, target_lat)[0]
            # 连续多次没有靠近目标则判定失败，防止死循环。
            if remaining >= prev_remaining - 1e-9:
                no_progress += 1
                if no_progress >= 5:
                    return None
            else:
                no_progress = 0
            lon, lat = new_lon, new_lat
            eta += vac
            if remaining < dist or prev_remaining < dist:
                return abs(eta - eta_start), lon, lat
        return None

    # 牛顿法所需的数值导数（沿父点 COG 的距离）。
    def _route_deriv(self, parent: VlmPoint, x: float, dt_sec: float) -> float:
        """牛顿法所需的数值导数（沿父点 COG 的距离）。"""
        min_gap = max(x / 100.0, 0.01)
        xr = x + min_gap
        xl = max(x / 100.0, x - min_gap)
        tlat, tlon = dest_point(parent.lat, parent.lon, parent.cap_origin, xr)
        rr = self._calculate_time_route(parent, tlon, tlat, parent.eta)
        tlat, tlon = dest_point(parent.lat, parent.lon, parent.cap_origin, xl)
        rl = self._calculate_time_route(parent, tlon, tlat, parent.eta)
        if rr is None or rl is None or abs(xr - xl) < 1e-12:
            return 0.0
        return (rr[0] - rl[0]) / (xr - xl)

    # ---------------------------------------------------------------- arrival
    # 到达判定：终点半径内、直线无阻挡且一个时间步内可达。
    def _arrival_check(self, new_iso: Isochrone, dt: float):
        """检查新等时线是否已到达终点。

        参数：
          new_iso: 新等时线。
          dt: 当前时间步（分钟）。
        返回：
          (最佳点, 剩余秒数)；未到达时最佳点为 None。
        """
        radius = self.propulsion.max_speed * 1.1 * (dt / 60.0)
        best = None
        best_time = float("inf")
        for pt in new_iso.points:
            if pt.is_dead:
                continue
            if pt.dist_arrival >= radius:
                continue
            if not self._line_clear((pt.lon, pt.lat), (self.arrival_lon, self.arrival_lat)):
                continue
            res = self._calculate_time_route(
                pt,
                self.arrival_lon,
                self.arrival_lat,
                pt.eta,
                limit=(dt + 1.0) * 60.0,
            )
            if res is None:
                continue
            if res[0] <= dt * 60.0 and res[0] < best_time:
                best = pt
                best_time = res[0]
        return best, best_time

    # 沿 origin 父链回溯生成路径，arrived 时追加终点。
    def _reconstruct(self, point: VlmPoint, final_eta: float, arrived: bool) -> List[VlmPoint]:
        """沿 origin 父链回溯生成路径。

        参数：
          point: 终点或最后一点。
          final_eta: 最终 ETA（epoch 秒）。
          arrived: 是否真正到达。
        返回：
          list[VlmPoint]，从起点到终点/最后点的路径。
        """
        chain: List[VlmPoint] = []
        cur: Optional[VlmPoint] = point
        while cur is not None:
            chain.append(cur)
            if cur.is_start:
                break
            cur = cur.origin
        chain.reverse()
        if arrived:
            end = VlmPoint(
                lon=self.arrival_lon,
                lat=self.arrival_lat,
                eta=final_eta,
            )
            end.cap_arrival = 0.0
            chain.append(end)
        if chain:
            chain[0].not_simplificable = True
        return chain

    # 用已有点的凸包近似 qtVlm 的 shapeIso（屏幕坐标）。
    def _shape_poly(self, isochrones: Sequence[Isochrone]) -> Optional[List[Point]]:
        """用已有点的凸包近似 shapeIso（屏幕坐标）。"""
        pts: List[Point] = []
        for iso in isochrones:
            for p in iso.points:
                if not p.is_dead:
                    pts.append((p.x, p.y))
        hull = convex_hull(pts)
        return hull if len(hull) >= 3 else None
