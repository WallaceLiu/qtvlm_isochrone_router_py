"""风、海流、海浪场及数据适配器。

路由只依赖一个小协议：``sample(lon, lat, t)`` 返回
``(speed_kn, from_deg)`` 或 ``None``。``UniformWind`` 用于测试/演示；
NetCDF 适配器读取 docs/isochrone-routing-analysis.md 第 8.9 节的样例数据。
"""

from __future__ import annotations

import glob
import math
from typing import Iterable, List, Optional, Sequence

import numpy as np

from .debug import trace

MPS_TO_KNOTS = 1.9438445


class WindField:
    """风场协议：``sample`` 返回 (节, 来向度) 或 None；可选 current/wave_at。"""

    min_time: float = 0.0
    max_time: float = 1e18

    def sample(self, lon: float, lat: float, t: float):
        """采样风场，返回 (速度, 来向) 或 None。"""
        raise NotImplementedError

    def current(self, lon: float, lat: float, t: float):
        """采样海流，默认无海流。"""
        return None

    def wave_at(self, lon: float, lat: float, t: float):
        """采样浪高，默认无浪高数据。"""
        return None


class UniformWind(WindField):
    def __init__(
        self,
        speed: float,
        direction: float,
        current_speed: float = 0.0,
        current_direction: float = 0.0,
        wave: Optional[float] = None,
        min_time: float = 0.0,
        max_time: float = 1e18,
    ) -> None:
        """构造常量风/流场（用于测试和演示）。"""
        self.speed = float(speed)
        self.direction = float(direction) % 360.0
        self.current_speed = float(current_speed)
        self.current_direction = float(current_direction) % 360.0
        self.wave = wave
        self.min_time = float(min_time)
        self.max_time = float(max_time)

    def sample(self, lon: float, lat: float, t: float):
        """返回常量风；超出时间范围返回 None。"""
        if t < self.min_time or t > self.max_time:
            return None
        return self.speed, self.direction

    def current(self, lon: float, lat: float, t: float):
        """返回常量海流；流速为 0 时返回 None。"""
        if self.current_speed <= 0:
            return None
        return self.current_speed, self.current_direction

    def wave_at(self, lon: float, lat: float, t: float):
        """返回常量浪高。"""
        return self.wave


class _GridInterp:
    """规则经纬网格：时间线性、空间伪 Hermite；任一角点缺测返回 None。"""

    def __init__(self, times: Sequence[float], lats: Sequence[float], lons: Sequence[float]) -> None:
        """保存网格轴并按时间升序、纬度升序整理。"""
        times_arr = np.asarray(times, dtype=float)
        order = np.argsort(times_arr)
        self.times = times_arr[order]
        self.lats = np.asarray(lats, dtype=float)
        self.lons = np.asarray(lons, dtype=float)
        if len(self.times) == 0:
            raise ValueError("grid has no time steps")
        if self.lats[0] > self.lats[-1]:
            self.lats = self.lats[::-1]
            self._flip_lat = True
        else:
            self._flip_lat = False
        self.min_time = float(self.times[0])
        self.max_time = float(self.times[-1])

    # 时间括号：返回相邻两个时次及线性权重；超出范围返回 None。
    def _time_bracket(self, t: float):
        """返回相邻时次索引与线性权重；越界返回 None。"""
        if t < self.times[0] or t > self.times[-1]:
            return None
        if len(self.times) == 1:
            return 0, 0, 0.0
        k1 = int(np.searchsorted(self.times, t, side="right"))
        if k1 <= 0:
            return 0, 0, 0.0
        if k1 >= len(self.times):
            last = len(self.times) - 1
            return last, last, 0.0
        k0 = k1 - 1
        span = self.times[k1] - self.times[k0]
        frac = 0.0 if span <= 0 else (t - self.times[k0]) / span
        return k0, k1, float(frac)

    # 空间括号：处理经度回绕，返回四个角点的索引与双线性权重。
    def _spatial(self, lon: float, lat: float):
        """返回四角索引与双线性权重；越界返回 None。"""
        lons = self.lons
        lats = self.lats
        if len(lons) < 2 or len(lats) < 2:
            return None
        if not math.isfinite(lon) or not math.isfinite(lat):
            return None
        if lat < lats[0] or lat > lats[-1]:
            return None

        lon_adj = lon
        if lons[-1] <= 180.0 and lon_adj > lons[-1]:
            lon_adj -= 360.0
        elif lons[-1] > 180.0 and lon_adj < 0.0:
            lon_adj += 360.0
        if lon_adj < lons[0]:
            lon_adj += 360.0
        if lon_adj > lons[-1]:
            lon_adj -= 360.0
        if lon_adj < lons[0] or lon_adj > lons[-1]:
            return None

        i1 = int(np.searchsorted(lons, lon_adj, side="right"))
        i1 = min(max(i1, 1), len(lons) - 1)
        i0 = i1 - 1
        if lons[i1] == lons[i0]:
            fx = 0.0
        else:
            fx = (lon_adj - lons[i0]) / (lons[i1] - lons[i0])
        fx = max(0.0, min(1.0, fx))

        j1 = int(np.searchsorted(lats, lat, side="right"))
        j1 = min(max(j1, 1), len(lats) - 1)
        j0 = j1 - 1
        if lats[j1] == lats[j0]:
            fy = 0.0
        else:
            fy = (lat - lats[j0]) / (lats[j1] - lats[j0])
        fy = max(0.0, min(1.0, fy))
        return i0, i1, fx, j0, j1, fy

    @staticmethod
    # 四角伪 Hermite 插值；任一角点缺测则返回 None。
    def _bilinear(arr: np.ndarray, k: int, sp, flip_lat: bool) -> Optional[float]:
        """四角伪 Hermite 插值；任一角点缺测返回 None。"""
        i0, i1, fx, j0, j1, fy = sp
        nlat = arr.shape[1]
        if flip_lat:
            j0 = nlat - 1 - j0
            j1 = nlat - 1 - j1
        try:
            a = float(arr[k, j0, i0])
            b = float(arr[k, j0, i1])
            c = float(arr[k, j1, i0])
            d = float(arr[k, j1, i1])
        except IndexError:
            return None
        if not all(math.isfinite(v) for v in (a, b, c, d)):
            return None
        sx = (3.0 - 2.0 * fx) * fx * fx
        sy = (3.0 - 2.0 * fy) * fy * fy
        x1 = (1.0 - sx) * a + sx * b
        x2 = (1.0 - sx) * c + sx * d
        return (1.0 - sy) * x1 + sy * x2

    # 先做空间插值，再在相邻时次之间线性插值。
    def _interp(self, arr: np.ndarray, lon: float, lat: float, t: float) -> Optional[float]:
        """空间插值后，在相邻时次之间线性插值。"""
        if arr.ndim != 3:
            return None
        tb = self._time_bracket(t)
        sp = self._spatial(lon, lat)
        if tb is None or sp is None:
            return None
        k0, k1, ft = tb
        v0 = self._bilinear(arr, k0, sp, self._flip_lat)
        if v0 is None:
            return None
        if k1 == k0 or ft == 0.0:
            return v0
        v1 = self._bilinear(arr, k1, sp, self._flip_lat)
        if v1 is None:
            return None
        return v0 + (v1 - v0) * ft


class GridField(_GridInterp, WindField):
    """向量风/流场：分别插值 U、V、模长；方向由 atan2(-u,-v) 转为来向。"""

    def __init__(self, times, lats, lons, u, v, wave=None, as_current: bool = False) -> None:
        """构造向量场；as_current=True 表示海流而非风。"""
        _GridInterp.__init__(self, times, lats, lons)
        self.as_current = as_current
        u = np.asarray(u, dtype=float)
        v = np.asarray(v, dtype=float)
        if u.shape != v.shape or u.ndim != 3:
            raise ValueError(f"u/v must be 3-D and equal shape, got {u.shape} and {v.shape}")
        if u.shape[0] == len(self.times) and self._flip_lat:
            u = u[:, ::-1, :]
            v = v[:, ::-1, :]
        # 与基类同步排序时间轴。
        if len(self.times) != u.shape[0]:
            raise ValueError("time axis does not match field shape")
        order = np.argsort(np.asarray(times, dtype=float))
        self.u = u[order]
        self.v = v[order]
        self.mag = np.hypot(self.u, self.v)
        self.wave = None
        if wave is not None:
            wave = np.asarray(wave, dtype=float)
            if wave.ndim == 3 and wave.shape[0] == u.shape[0]:
                if self._flip_lat:
                    wave = wave[:, ::-1, :]
                self.wave = wave[order]

    # U/V 与模长分别插值：方向来自 U/V，速度大小来自单独插值的模长。
    def _vector(self, u_arr, v_arr, mag_arr, lon, lat, t):
        """插值向量场并返回 (速度, 来向)。

        参数：
          u_arr/v_arr/mag_arr: U、V、模长数组。
          lon/lat/t: 查询经度/纬度/时间。
        返回：
          (speed_kn, from_deg) 或 None（缺测/越界）。
        """
        u = self._interp(u_arr, lon, lat, t)
        v = self._interp(v_arr, lon, lat, t)
        mag = self._interp(mag_arr, lon, lat, t)
        if u is None or v is None or mag is None:
            return None
        if mag < 1e-9:
            return 0.0, 0.0
        direction = math.degrees(math.atan2(-u, -v)) % 360.0
        return float(mag), float(direction)

    def sample(self, lon: float, lat: float, t: float):
        """采样风场，返回 (节, 来向度)；海流模式返回 None。"""
        if self.as_current:
            return None
        return self._vector(self.u, self.v, self.mag, lon, lat, t)

    def current(self, lon: float, lat: float, t: float):
        """采样海流，返回 (节, 来向度)；风场模式返回 None。"""
        if not self.as_current:
            return None
        return self._vector(self.u, self.v, self.mag, lon, lat, t)

    def wave_at(self, lon: float, lat: float, t: float):
        """采样浪高；没有浪高数据时返回 None。"""
        if self.wave is None:
            return None
        return self._interp(self.wave, lon, lat, t)


# 标量场（如有效波高）：与向量场共用时间/空间插值。
class ScalarGrid(_GridInterp):
    def __init__(self, times, lats, lons, values, direction=None) -> None:
        """构造标量场（如浪高），可选附带方向场（如浪的来向）。"""
        _GridInterp.__init__(self, times, lats, lons)
        values = np.asarray(values, dtype=float)
        if values.ndim != 3:
            raise ValueError(f"scalar grid must be 3-D, got {values.shape}")
        if self._flip_lat:
            values = values[:, ::-1, :]
        order = np.argsort(np.asarray(times, dtype=float))
        self.values = values[order]
        self.direction = None
        if direction is not None:
            direction = np.asarray(direction, dtype=float)
            if direction.shape != values.shape:
                raise ValueError(f"direction shape {direction.shape} != values shape {values.shape}")
            if self._flip_lat:
                direction = direction[:, ::-1, :]
            self.direction = direction[order]

    def sample(self, lon: float, lat: float, t: float):
        """采样标量值；越界/缺测返回 None。"""
        return self._interp(self.values, lon, lat, t)

    def wave_at(self, lon: float, lat: float, t: float):
        """浪高采样，与 sample 等价。"""
        return self.sample(lon, lat, t)

    def wave_dir_at(self, lon: float, lat: float, t: float):
        """采样浪的来向（度）；没有方向场时返回 None。"""
        if self.direction is None:
            return None
        return self._interp(self.direction, lon, lat, t)


# --------------------------------------------------------------------- NetCDF


# 依次尝试默认/scipy/h5netcdf/netcdf4 后端；HDF5 文件需要 h5netcdf + h5py。
def _open_dataset(path: str):
    """按可用后端打开 NetCDF 数据集。

    参数：
      path: str，NetCDF 文件路径。
    返回：
      xarray.Dataset。
    异常：
      RuntimeError：所有后端均失败时抛出。
    """
    trace("open_dataset", path=path)
    try:
        import xarray as xr
    except ImportError as exc:
        raise RuntimeError("xarray is required for NetCDF input; run `uv sync --extra netcdf`") from exc

    errors: List[str] = []
    for engine in (None, "scipy", "h5netcdf", "netcdf4"):
        try:
            if engine is None:
                return xr.open_dataset(path)
            return xr.open_dataset(path, engine=engine)
        except Exception as exc:  # noqa: BLE001 - 依次尝试所有可用后端
            errors.append(f"{engine or 'default'}: {exc}")
    raise RuntimeError(
        "could not open NetCDF file; run `uv sync --extra netcdf` "
        "(xarray + scipy + h5netcdf/h5py) or install `netCDF4`. " + " | ".join(errors)
    )


def _pick_var(ds, names: Iterable[str]):
    """按候选名从数据集中选择变量。"""
    for name in names:
        if name in ds:
            return ds[name]
    lowered = {str(name).lower(): name for name in ds.data_vars}
    for name in names:
        if name.lower() in lowered:
            return ds[lowered[name.lower()]]
    raise KeyError(f"none of {list(names)} found in {list(ds.data_vars)}")


def _squeeze_to_3d(values: np.ndarray) -> np.ndarray:
    """把变量数组压成 (time, lat, lon)。"""
    arr = np.asarray(values, dtype=float)
    while arr.ndim > 3:
        if arr.shape[0] == 1:
            arr = arr[0]
        elif arr.shape[1] == 1:
            arr = arr[:, 0, ...]
        else:
            arr = arr[:, 0, ...]
    if arr.ndim == 2:
        arr = arr[np.newaxis, :, :]
    return arr


def _times_epoch(ds) -> np.ndarray:
    """把数据集时间轴转为 UTC epoch 秒。"""
    t = np.asarray(ds["time"].values)
    if np.issubdtype(t.dtype, np.datetime64):
        return t.astype("datetime64[s]").astype(np.int64).astype(float)
    return t.astype(float)


def _unit_scale(units: str, kind: str) -> float:
    """根据单位返回换算系数（m/s→节、cm→m）。"""
    units = (units or "").lower().replace(" ", "")
    if kind == "speed":
        if "knot" in units or "kt" in units:
            return 1.0
        if "cm/s" in units or "cms-1" in units:
            return 0.019438445
        return MPS_TO_KNOTS
    if kind == "wave":
        if units in ("cm", "centimeter", "centimeters"):
            return 0.01
        return 1.0
    return 1.0


# 读取多个文件，跳过不含目标变量的文件（smoc 东/北向分开存放），拼接后按时间排序。
def _load_arrays(paths: Sequence[str], var_names: Iterable[str], kind: str, depth_index: Optional[int] = None):
    """读取多个 NetCDF 文件的同一变量，拼成按时间排序的三维数组。

    参数：
      paths: 文件路径列表。
      var_names: 候选变量名（按优先级）。
      kind: "speed" 或 "wave"，决定单位换算。
      depth_index: 可选的深度层索引。
    返回：
      (times, lats, lons, values)。
    """
    trace("load_arrays", files=len(paths), kind=kind, variables=var_names)
    times: List[np.ndarray] = []
    arrays: List[np.ndarray] = []
    lats = lons = None
    scale = None
    for path in paths:
        ds = _open_dataset(path)
        try:
            var = _pick_var(ds, var_names)
        except KeyError:
            # smoc 的东向/北向速度分文件存放。
            ds.close()
            continue
        arr = _squeeze_to_3d(var.values)
        if depth_index is not None and arr.ndim > 3:
            arr = arr[:, depth_index, ...]
        if scale is None:
            scale = _unit_scale(var.attrs.get("units", ""), kind)
        arr = arr * scale
        times.append(_times_epoch(ds))
        arrays.append(arr)
        if lats is None:
            lats = np.asarray(ds["latitude"].values, dtype=float)
            lons = np.asarray(ds["longitude"].values, dtype=float)
            if lats[0] > lats[-1]:
                lats = lats[::-1]
                arrays[-1] = arrays[-1][:, ::-1, :]
        ds.close()

    if not arrays:
        raise ValueError(f"no input files contain any of {list(var_names)}")
    all_times = np.concatenate(times)
    all_arr = np.concatenate(arrays, axis=0)
    order = np.argsort(all_times)
    trace(
        "load_arrays.done",
        kind=kind,
        files=len(arrays),
        shape=all_arr.shape,
        time_start=float(all_times[order][0]),
        time_end=float(all_times[order][-1]),
    )
    return all_times[order], lats, lons, all_arr[order]


# ec_1p：10m U/V 风场。
def load_ec_wind(paths: Sequence[str], pattern: Optional[str] = None) -> GridField:
    """读取 ec_1p 10 米 U/V 风场。

    参数：
      paths: 文件路径列表。
      pattern: 可选通配符；提供时覆盖 paths。
    返回：
      GridField，风速单位为节。
    """
    if pattern:
        paths = sorted(glob.glob(pattern))
    if not paths:
        raise ValueError("no ec_1p NetCDF files")
    t, lat, lon, u = _load_arrays(paths, ["UGRD_10maboveground", "u10", "UGRD_10MABOVEGROUND"], "speed")
    _, _, _, v = _load_arrays(paths, ["VGRD_10maboveground", "v10", "VGRD_10MABOVEGROUND"], "speed")
    if u.shape != v.shape:
        raise ValueError(f"u/v shape mismatch: {u.shape} vs {v.shape}")
    field = GridField(t, lat, lon, u, v)
    trace("load_ec_wind", files=len(paths), shape=u.shape, time_steps=len(t))
    return field


# smoc：表层东/北向海流；两个文件分别提供 U/V。
def load_smoc_current(paths: Sequence[str], pattern: Optional[str] = None) -> GridField:
    """读取 smoc 表层东向/北向海流。

    参数：
      paths: 两个分量文件的路径列表。
      pattern: 可选通配符；提供时覆盖 paths。
    返回：
      GridField，as_current=True，流速单位为节。
    """
    if pattern:
        paths = sorted(glob.glob(pattern))
    if not paths:
        raise ValueError("no smoc NetCDF files")
    t, lat, lon, u = _load_arrays(paths, ["WATER_EASTWARD_SPEED", "uo", "water_eastward_speed"], "speed")
    _, _, _, v = _load_arrays(paths, ["WATER_NORTHWARD_SPEED", "vo", "water_northward_speed"], "speed")
    if u.shape != v.shape:
        raise ValueError(f"u/v shape mismatch: {u.shape} vs {v.shape}")
    field = GridField(t, lat, lon, u, v, as_current=True)
    trace("load_smoc_current", files=len(paths), shape=u.shape, time_steps=len(t))
    return field


# 海浪：有效波高标量场（周期/波向不参与路由）。
def load_wave(
    paths: Sequence[str],
    pattern: Optional[str] = None,
    direction_paths: Optional[Sequence[str]] = None,
) -> ScalarGrid:
    """读取有效波高标量场，可选读取浪的来向(SEA_WAVE_DIRECTION)。

    参数：
      paths: 浪高文件路径列表。
      pattern: 可选通配符；提供时覆盖 paths。
      direction_paths: 浪向文件路径列表。
    返回：
      ScalarGrid，波高单位为米；有方向文件时可调用 wave_dir_at()。
    """
    if pattern:
        paths = sorted(glob.glob(pattern))
    if not paths:
        raise ValueError("no wave NetCDF files")
    t, lat, lon, wave = _load_arrays(paths, ["SEA_WAVE_HEIGHT", "swh", "VHM0", "wave_height"], "wave")
    direction = None
    if direction_paths:
        td, latd, lond, direction = _load_arrays(
            direction_paths,
            ["SEA_WAVE_DIRECTION", "mdir", "wave_direction"],
            "wave",
        )
        if td.shape != t.shape or direction.shape != wave.shape:
            raise ValueError("wave direction time/shape does not match wave height")
        if not (np.allclose(lat, latd) and np.allclose(lon, lond)):
            raise ValueError("wave direction grid does not match wave height grid")
    field = ScalarGrid(t, lat, lon, wave, direction=direction)
    trace("load_wave", files=len(paths), shape=wave.shape, time_steps=len(t))
    return field


# GRIB：可选 cfgrib 适配器；未安装时给出安装提示。
def load_grib_wind(paths: Sequence[str]) -> GridField:
    """使用 cfgrib 读取 GRIB 风场的可选适配器。"""
    try:
        import cfgrib
        import xarray as xr
    except ImportError as exc:
        raise RuntimeError("GRIB input needs cfgrib; run `uv sync --extra grib`") from exc

    datasets = []
    for path in paths:
        datasets.append(cfgrib.open_dataset(path, backend_kwargs={"indexpath": ""}))
    if not datasets:
        raise ValueError("no GRIB files")
    ds = xr.merge(datasets, compat="override") if len(datasets) > 1 else datasets[0]
    u_name = next((n for n in ("u10", "UGRD_10maboveground", "u") if n in ds), None)
    v_name = next((n for n in ("v10", "VGRD_10maboveground", "v") if n in ds), None)
    if u_name is None or v_name is None:
        raise KeyError(f"could not find u10/v10 in GRIB; variables={list(ds.data_vars)}")
    t = _times_epoch(ds)
    lat = np.asarray(ds["latitude"].values, dtype=float)
    lon = np.asarray(ds["longitude"].values, dtype=float)
    u = _squeeze_to_3d(ds[u_name].values) * _unit_scale(ds[u_name].attrs.get("units", ""), "speed")
    v = _squeeze_to_3d(ds[v_name].values) * _unit_scale(ds[v_name].attrs.get("units", ""), "speed")
    if lat[0] > lat[-1]:
        lat = lat[::-1]
        u = u[:, ::-1, :]
        v = v[:, ::-1, :]
    order = np.argsort(t)
    return GridField(t[order], lat, lon, u[order], v[order])
