# 商船动力模型实现方案(Commercial Ship Propulsion Model — Implementation Plan)

> **状态(Status)**：P1–P5 已实现(2026-12-05)；H2–H5 与 P6–P10 为后续阶段。  
> **日期(Date)**：2026-12-04  
> **范围(Scope)**：在 `qtvlm_router` 中引入可替换的推进模型(propulsion model)，支持帆船极曲线、商船常数服务航速、速度-功率曲线和气象阻力修正。  
> **相关文档(Related)**：[qtvlm_router/README.md](../qtvlm_router/README.md) 的“帆船动力模型”与“统一支持多种速度模型”小节；[等时线算法分析](isochrone-routing-analysis.md)。

---

## 1. 背景与目标(Background and goals)

### 1.1 背景

当前 `qtvlm_router` 的推进模型固定为帆船极曲线(sailboat polar)：

- `qtvlm_router/polar.py::Polar` 按 TWS/TWA 双线性查船速；
- `qtvlm_router/router.py::IsochroneRouter._polar_speed` 用最佳 VMG(BVMG)限角并做 `cos` 缩放；
- `_calculate_time_route` 使用 BVMG 换舷逻辑和 `speed_loss_on_tack`；
- `_arrival_check` 和 `_remove_crossed_segments` 使用 `Polar.max_speed`；
- `cli.py::cmd_route` 强制加载 `--polar`。

商船/货船的船速不由 TWA/TWS 极曲线决定，而主要由服务航速、主机功率、吃水/排水量、气象阻力、海流和运营限制决定。直接把帆船极曲线套到商船上没有物理意义。

### 1.2 目标

1. 引入统一推进协议(propulsion protocol)，让路由主循环不再依赖 `Polar` 具体类型。
2. 支持以下速度模型，并允许组合：
   - 常数服务航速(constant service speed)
   - 速度-功率曲线(speed-power curve)
   - 气象阻力修正(weather factor)
   - 帆船极曲线(sail polar)
3. 支持“静水速度模型 + 气象修正”的组合，例如“速度-功率 + 风浪修正”。
4. CLI/TOML 配置选择模型；保留 `--polar` 作为帆船兼容入口。
5. 保持现有帆船路由行为不变，现有测试全部通过。
6. JSON 输出记录实际使用的推进模型，便于复盘和对比。
7. 第一版目标函数仍为 ETA；预留多目标函数接口，后续扩展见第 15 节。
8. **长期逐步、阶段性地完整实现船舶水动力学求解器**；第一版先交付工程可用的速度模型，后续按 1.4 的 H1–H5 扩展阻力、推进、环境力与验证。

### 1.3 非目标(Non-goals)

- 第一版不交付完整水动力学求解器；长期按 1.4 节逐步、阶段性地完整实现，完整求解器不是永久非目标。
- 不实现燃油/排放/成本等多目标路由；当前路由目标仍是 ETA。多目标协议、权重/约束/Pareto 方案见第 15 节，作为后续独立阶段。
- 第一版不实现主机转速闭环、螺旋桨效率曲线、纵倾优化、浅水效应等高级模型；这些纳入 1.4 的 H2–H4。
- 不改变 GRIB/NetCDF 数据读取、等时线剪枝、清理和输出格式的主体逻辑。

### 1.4 水动力学求解器的阶段性目标(Phased hydrodynamics roadmap)

**长期目标(long-term goal)**：逐步、阶段性地完整实现船舶水动力学求解器。第一版先交付工程可用(engineering-grade)的推进/速度模型；后续逐步用阻力、推进、主机和环境力的物理模型替换或校准查表模型。

这里的“完整”指可用于航线优化的工程级 3-DOF（纵荡/横荡/艏摇）阻力-推进-环境力模型，并通过实船或模型试验标定；不强制要求 CFD，但预留高保真求解器后端接口。

| 阶段 | 内容 | 输出 | 与当前代码关系 |
|---|---|---|---|
| H1 工程速度模型 | 常数服务航速、速度-功率、气象修正、帆船极曲线 | 可用的 `PropulsionModel` | 本方案 P1–P5 |
| H2 静水阻力与推进 | 摩擦阻力、剩余阻力、螺旋桨敞水、主机 SFOC、吃水/排水量/纵倾 | `ResistanceModel` + `EngineModel`，速度-功率曲线由物理模型生成 | 替换 H1 的经验曲线，接口不变 |
| H3 环境阻力 | 风阻力、波浪增阻、浪向、浅水效应 | `EnvironmentForceModel`，气象修正由物理模型生成 | 替代/校准 H1 的气象修正表 |
| H4 完整耦合 | 阻力 + 推进 + 主机 + 环境力耦合，3-DOF 速度求解 | `HydrodynamicsModel` 实现 `PropulsionModel` | 内部实现替换，路由接口不变 |
| H5 验证与标定 | 实船/模型试验、基准航线、误差与不确定性 | 验证报告、参数标定 | 回归/金标准测试 |

**原则(principles)**：

- 路由层始终只依赖 `PropulsionModel`；H2–H5 只替换内部实现，不改等时线主循环。
- 每个阶段保留 H1 作为回退/基准；数据不足时允许退回经验公式或查表，并记录 `warnings`。
- 任何阶段都不改变几何剪枝、海流叠加和输出主体结构。
- H2–H5 作为后续独立阶段实施，不阻塞第一版 P1–P5。

---

## 2. 当前代码与接入点(Current code and integration points)

### 2.1 当前推进相关代码

| 功能 | 位置 |
|---|---|
| 极曲线加载/格式 | `qtvlm_router/polar.py::Polar.load` |
| 双线性速度查表 | `qtvlm_router/polar.py::Polar._speed` |
| 船速接口 | `qtvlm_router/polar.py::Polar.speed` |
| 最大船速 | `qtvlm_router/polar.py::Polar.max_speed` |
| 最佳 VMG 限角 | `qtvlm_router/polar.py::Polar.bvmg_up`、`bvmg_down` |
| 快速模型限速 | `qtvlm_router/router.py::IsochroneRouter._polar_speed` |
| 快速模型推进 | `qtvlm_router/router.py::IsochroneRouter._advance` |
| 路线模块 | `qtvlm_router/router.py::IsochroneRouter._calculate_time_route` |
| 到达半径 | `qtvlm_router/router.py::IsochroneRouter._arrival_check` |
| 剪枝距离上限 | `qtvlm_router/router.py::IsochroneRouter._remove_crossed_segments` |
| 换舷损失参数 | `qtvlm_router/params.py::RoutageParams.speed_loss_on_tack` |
| CLI 极曲线加载 | `qtvlm_router/cli.py::cmd_route`、`_make_fields` |

### 2.2 为什么不能直接在 `_polar_speed` 里加 `if`

- 商船速度不依赖 TWA，BVMG 的 `cos` 缩放不适用；
- 路线模块的换舷逻辑(`change tack`)也不适用；
- `max_speed` 语义不同（帆船是极曲线最大船速，商船是服务/最大航速）；
- 速度可能需要浪高、相对浪向、主机功率等额外输入；
- 直接分支会让 `router.py` 变成船型判断中心，不利于后续扩展。

因此采用**统一协议 + 模型适配器 + 组合**，路由只调用接口。

---

## 3. 总体架构(Architecture)

```mermaid
flowchart LR
    C["TOML / CLI / JSON 配置"] --> F["create_propulsion() 工厂"]
    F --> M["PropulsionModel 协议"]
    M --> S["SailPolarModel"]
    M --> K["ConstantSpeedModel"]
    M --> P["SpeedPowerModel"]
    M --> W["WeatherAdjustedModel<br/>base + weather"]
    W --> K
    W --> P
    R["IsochroneRouter"] --> M
    R -->|"max_speed"| A["到达半径 / maxDist"]
    R -->|"speed()"| Q["快速模型 / 路线模块"]
```

### 3.1 分层

1. **数据层**：`wind.py` 提供风、海流、浪高采样；海流由路由单独叠加。
2. **推进层**：`propulsion.py` 提供模型协议、适配器和工厂；不依赖 Qt。
3. **路由层**：`router.py` 只调用 `speed()`、`max_speed`、`is_sail`、`bvmg_`*。
4. **接口层**：`cli.py` / `io.py` 负责配置解析、模型选择和元数据输出。

---

## 4. 统一推进协议(Propulsion protocol)

### 4.1 接口定义

建议放在新文件 `qtvlm_router/propulsion.py`：

```python
from typing import Protocol


class PropulsionModel(Protocol):
    """推进模型统一接口。"""

    max_speed: float          # 节，用于到达半径/maxDist
    is_sail: bool             # 是否启用 BVMG/换舷逻辑

    def speed(
        self,
        tws: float,
        twa: float,
        *,
        wave_height: float | None = None,
        wave_dir: float | None = None,
        heading: float | None = None,
    ) -> float:
        """返回船体相对水的速度（节）；海流由路由单独叠加。

        wave_dir 为浪的来向（度）；heading 为船首向（度）。
        模型内部可用 wave_rel = abs(wrap180(wave_dir - heading)) 计算相对浪向。
        """
        ...

    def bvmg_up(self, tws: float) -> float:
        """上风最佳 VMG 角（度）；商船返回 0。"""
        ...

    def bvmg_down(self, tws: float) -> float:
        """下风最佳 VMG 角（度）；商船返回 180。"""
        ...
```

### 4.2 语义约定

| 项目 | 约定 |
|---|---|
| `tws` | 真风速(true wind speed)，节 |
| `twa` | 真风角(true wind angle)，度；正负表示左右舷 |
| `wave_height` | 有效波高(significant wave height)，米；第一版必须可用 |
| `wave_dir` | 浪的来向(wave from direction)，度；第一版必须可用 |
| `heading` | 船首向(ship heading)，度；用于把绝对浪向换算成相对浪向 |
| `wave_rel` | 相对浪向，`abs(wrap180(wave_dir - heading))`；0° 为顶浪，180° 为顺浪 |
| `speed()` 返回值 | 船体相对水速度(through-water speed)，节；**不含海流** |
| 海流 | 由 `router.py` 的 `calculate_sum_vect` 叠加，推进模型不得重复计入 |
| `max_speed` | 用于到达半径和 `maxDist`；商船可设最大服务航速或功率上限对应航速 |
| `is_sail` | `True` 才走 BVMG 和换舷损失；商船为 `False` |

### 4.3 可选扩展

为未来“最小油耗/多目标”预留（第一版不实现；见第 15 节）：

```python
def power(self, speed: float, tws: float, twa: float, *, wave_height: float | None = None) -> float:
    """返回该航速所需的主机功率(kW)。"""

def fuel_rate(self, speed: float, tws: float, twa: float, *, wave_height: float | None = None) -> float:
    """返回燃油消耗率(kg/h)。"""
```

当前路由目标仍是 ETA，因此这两个方法不参与计算。

---

## 5. 速度模型(Adapters)

### 5.1 帆船模型 `SailPolarModel`

- 包装现有 `Polar`，保持现有行为：
  - `speed()` → `Polar.speed(tws, twa)`；
  - `bvmg_up/down()` → `Polar.bvmg_up/down()`；
  - `max_speed` → `Polar.max_speed`；
  - `is_sail=True`。
- `--polar` 自动创建该模型。
- 现有帆船路线、BVMG、换舷损失保持不变。

### 5.2 常数服务航速 `ConstantSpeedModel`

```python
class ConstantSpeedModel:
    def __init__(self, service_speed: float, max_speed: float | None = None):
        self.service_speed = service_speed
        self.max_speed = max_speed or service_speed
        self.is_sail = False

    def speed(self, tws, twa, *, wave_height=None, wave_dir=None, heading=None):
        return self.service_speed

    def bvmg_up(self, tws):
        return 0.0

    def bvmg_down(self, tws):
        return 180.0
```

适用：初步验证、缺少功率数据、只关心航线和 ETA 量级。可叠加气象修正。

### 5.3 速度-功率模型 `SpeedPowerModel`

输入：

- `curve`: `[[speed_kn, power_kw], ...]`，速度单调递增；也可为字符串 `"cubic"`；
- `max_power`: 主机最大持续功率；
- `mode`: `service`（按服务航速）或 `power`（按目标功率）；
- `sea_margin`: 海况裕度(sea margin)，如 0.15；
- `max_speed`: 允许的最大航速。

**数据来源(data source)**：

- `power_curve` 由调用方/船东提供，通常来自实船试航(sea trial)、主机厂商功率曲线或船模试验；
- CLI 从 ship config 的 `[propulsion].power_curve` 读取，例如 `examples/ship_speed_power.toml`；
- 它是**船体/主机性能数据**，不是气象数据，也不会自动下载；
- 每个点为 `[航速/节, 主机功率/kW]`，曲线需满足：至少两个点、速度/功率为正、功率随速度非递减。

**缺失处理与三次方经验曲线(cubic fallback)**：

- 商船静水功率在常用航速段近似 `P ∝ V^3`，因此缺少实测曲线时支持经验回退：
  ```toml
  [propulsion]
  type = "speed_power"
  max_speed = 14.0
  service_speed = 12.0
  power_curve = "cubic"
  reference_speed = 12.0     # 参考航速（节）
  reference_power = 9000.0   # 参考航速对应功率（kW）
  ```

  生成 `P(v) = P_ref * (v / V_ref)^3` 的多点曲线；输出 `power_curve_source="cubic"`。
- 也可以省略 `power_curve`，用 `reference_power`（或 `max_power`）+ `reference_speed`（或 `service_speed`）生成三次方曲线。
- **必须提供参考功率**：没有 `reference_power`/`max_power` 时，绝对功率无从确定，工厂会报错，CLI 退出码 `2`；此时改用 `type="constant"`。
- 实测/试航曲线优先于三次方经验曲线；三次方仅用于初步航线/ETA 估算。
- 海况裕度 `sea_margin` 和气象修正仍独立叠加，不包含在三次方曲线里。
- 商船配置中的 `max_speed` 必须显式提供，不依赖曲线最大速度。

算法：

1. 若 `mode=service`：取 `service_speed`；若 `mode=power`：用 `power_curve` 反查静水航速。
2. 应用海况裕度：`calm_speed *= (1 - sea_margin)`。
3. 可选叠加气象修正；`speed = calm_speed * weather_factor`。
4. 夹取到 `[min_speed, max_speed]`，默认 `min_speed` 可配。

注意：

- 速度-功率曲线是“静水航速 vs 功率”，不是帆船极曲线；
- 曲线必须单调，否则工厂加载时报错；
- `max_speed` 取曲线最大速度或配置值。

### 5.4 气象阻力修正 `WeatherFactorModel`

第一版输入(first-version inputs)：

- 风速 `tws`、相对风角 `twa`；
- 浪高 `wave_height`；
- 浪的来向 `wave_dir` 与船首向 `heading`，换算相对浪向 `wave_rel`；
- 修正表或回归系数。

表格格式建议(relative wave direction)：

```csv
tws_kn,twa_deg,wave_height_m,wave_rel_deg,factor
0,0,0,0,1.00
10,0,2,0,0.95
10,90,2,90,0.97
20,0,4,0,0.80
20,90,4,90,0.85
```

接口建议：

```python
def factor(
    self,
    tws: float,
    twa: float,
    *,
    wave_height: float | None = None,
    wave_dir: float | None = None,
    heading: float | None = None,
) -> float:
    """返回速度修正系数；内部用 heading 计算相对浪向。"""
```

**数据来源(data source)**：

- 修正表是**船型相关的派生模型数据**，不是原始气象数据；原始风/浪/流来自 `ec_1p`、`海浪`、`smoc_1p` 等气象/海洋数据；
- 表通常来自船模试验、实船测试、CFD 或经验公式，由船东/建模方提供；
- CLI 从 `[propulsion.weather].table` 读取，或使用 `--ship-weather-table PATH` 覆盖；
- 它不是 GRIB/NetCDF 气象场，也不会自动下载或随预报更新。

**缺失处理(missing table)**：

| 情况 | 行为 |
|---|---|
| 没有 `[propulsion.weather]` 或 `type="none"` | 不做气象修正，等价于 `factor=1.0` |
| `type="table"` 但表路径不存在/为空 | `WeatherFactorModel.load` 报错，CLI 退出码 `2` |
| 表存在，但缺少某个必需气象输入（如缺浪向） | 该采样点返回 `1.0`，不做修正；路由继续 |
| 表只需要 `tws/twa` | 没有浪数据也能正常修正 |

建议：没有实船修正表时，第一版先用 `type="constant"` 或 `speed_power` 且不带 weather；需要更真实的商船速度时，再补 `weather_factor.csv` 并用试验/模型标定。

规则：

- 按 `tws/twa/wave_height/wave_rel` 多维线性插值；若表只有部分轴，缺省轴视为常数；
- `wave_rel = abs(wrap180(wave_dir - heading))`；0° 为顶浪(head sea)，180° 为顺浪(following sea)；
- 超出表格范围时夹到边界；
- `factor` 夹取到合理范围，如 `[0.3, 1.1]`；
- 数据缺失时返回 `1.0`，不阻塞路由；
- 气象修正只影响船速，不改航向。

### 5.5 组合模型 `WeatherAdjustedModel`

```python
class WeatherAdjustedModel:
    def __init__(self, base: PropulsionModel, weather: WeatherFactorModel):
        self.base = base
        self.weather = weather
        self.max_speed = base.max_speed
        self.is_sail = False

    def speed(self, tws, twa, *, wave_height=None, wave_dir=None, heading=None):
        factor = self.weather.factor(
            tws, twa,
            wave_height=wave_height,
            wave_dir=wave_dir,
            heading=heading,
        )
        return self.base.speed(
            tws, twa,
            wave_height=wave_height,
            wave_dir=wave_dir,
            heading=heading,
        ) * factor

    def bvmg_up(self, tws):
        return 0.0

    def bvmg_down(self, tws):
        return 180.0
```

这样以下组合都无需改路由：

- 常数服务航速；
- 常数 + 气象；
- 速度-功率；
- 速度-功率 + 气象；
- 帆船极曲线（走 `SailPolarModel`，不走气象组合）。

---

## 6. 配置与工厂(Configuration and factory)

### 6.1 TOML 示例

**常数服务航速：**

```toml
[propulsion]
type = "constant"
service_speed = 12.0
max_speed = 14.0

[propulsion.weather]
type = "none"
```

**速度-功率 + 气象修正：**

```toml
[propulsion]
type = "speed_power"
service_speed = 12.0
max_speed = 14.0
sea_margin = 0.15
mode = "service"          # service | power
max_power = 12000.0
power_curve = [[6.0, 2500.0], [10.0, 7000.0], [12.0, 9000.0], [14.0, 13000.0]]

[propulsion.weather]
type = "table"
table = "data/weather_factor.csv"
factor_min = 0.3
factor_max = 1.1

[wave]
height_nc = "data/SEA_WAVE_HEIGHT_20261008.nc"
direction_nc = "data/SEA_WAVE_DIRECTION_20261008.nc"
```

**速度-功率（无实测曲线，三次方经验回退）：**

```toml
[propulsion]
type = "speed_power"
service_speed = 12.0
max_speed = 14.0
mode = "service"
power_curve = "cubic"
reference_speed = 12.0
reference_power = 9000.0
```

**帆船：**

```toml
[propulsion]
type = "sail_polar"
polar = "base_dir/polar/boat_A35.csv"
polar_efficiency = 100.0
```

### 6.2 工厂

```python
def create_propulsion(config: dict) -> PropulsionModel:
    kind = config.get("type", "sail_polar")
    if kind == "sail_polar":
        return SailPolarModel(Polar.load(config["polar"], coeff=...))
    if kind == "constant":
        base = ConstantSpeedModel(...)
    elif kind == "speed_power":
        base = SpeedPowerModel(...)
    else:
        raise ValueError(f"unknown propulsion type: {kind}")

    weather = create_weather(config.get("weather", {"type": "none"}))
    if weather is not None:
        return WeatherAdjustedModel(base, weather)
    return base
```

### 6.3 CLI

新增：

- `--ship-model {constant,speed_power,sail_polar}`
- `--ship-config PATH`（TOML/JSON）
- `--ship-weather-table PATH`（可选快捷方式）
- `--wave-nc PATH`（浪高，已有）
- `--wave-direction-nc PATH`（浪向，新增）

兼容：

- `--polar PATH` 且未提供 `--ship-model/--ship-config` → `SailPolarModel`；
- 同时提供 `--polar` 与商船模型时，**报错**而不是静默忽略，避免误用；
- `--polar-efficiency` 仅对 `sail_polar` 生效。

完整示例(complete examples)：

先设置样例数据目录：

```bash
export QTVLM_SAMPLE_DATA="$HOME/project/routedb_bottomup/data/气象"
```

**1. 常数服务航速 +** `ec_1p` **风场**

```bash
uv run qtvlm-route route \
  --ship-config examples/ship_constant.toml \
  --wind-nc "$QTVLM_SAMPLE_DATA/ec_1p/WIND_PRES_2025061100_f0.nc" \
  --wind-nc "$QTVLM_SAMPLE_DATA/ec_1p/WIND_PRES_2025061100_f3.nc" \
  --wind-nc "$QTVLM_SAMPLE_DATA/ec_1p/WIND_PRES_2025061100_f6.nc" \
  --start 15,109 --end 15.2,109.2 \
  --start-time 2025-06-10T23:55:00Z \
  --angle-step 10 --max-isochrones 40 \
  --out cargo_wind.json
```

输出 JSON 中 `propulsion.type = "constant"`，`is_sail = false`。

**2. 速度-功率 + 气象修正 + 浪高/浪向**

样例海浪数据日期为 2026-10-08，使用合成风场单独验证推进/气象模型：

```bash
uv run qtvlm-route route \
  --ship-config examples/ship_speed_power.toml \
  --uniform-wind 10,0 \
  --wave-nc "$QTVLM_SAMPLE_DATA/海浪/SEA_WAVE_HEIGHT_20261008.nc" \
  --wave-direction-nc "$QTVLM_SAMPLE_DATA/海浪/SEA_WAVE_DIRECTION_20261008.nc" \
  --start 15,109 --end 15.2,109.2 \
  --start-time 2026-10-07T23:55:00Z \
  --angle-step 10 --max-isochrones 40 \
  --out cargo_weather.json
```

输出 `propulsion.type = "weather_adjusted"`，`propulsion.weather.type = "table"`；
也可用 `--ship-weather-table PATH` 覆盖 ship-config 中的气象表。

**2b. 速度-功率（三次方经验曲线）**

没有实测 `power_curve`、但有参考航速/功率时：

```bash
uv run qtvlm-route route \
  --ship-config examples/ship_speed_power_cubic.toml \
  --uniform-wind 10,0 \
  --start 0,0 --end 0,0.5 \
  --start-time 2025-01-01T00:00:00Z \
  --angle-step 10 --max-isochrones 40 \
  --out cargo_cubic.json
```

**3. 常数服务航速 +** `smoc_1p` **海流**

样例海流日期为 2025-04-28，与 `ec_1p` 不重叠，因此使用合成风场：

```bash
uv run qtvlm-route route \
  --ship-config examples/ship_constant.toml \
  --uniform-wind 10,0 \
  --current-nc "$QTVLM_SAMPLE_DATA/smoc_1p/WATER_EASTWARD_SPEED_20250428.nc" \
  --current-nc "$QTVLM_SAMPLE_DATA/smoc_1p/WATER_NORTHWARD_SPEED_20250428.nc" \
  --start 15,109 --end 15.2,109.2 \
  --start-time 2025-04-27T23:55:00Z \
  --angle-step 10 --max-isochrones 40 \
  --out cargo_current.json
```

**4. 帆船极曲线（保持旧用法）**

```bash
uv run qtvlm-route route \
  --polar base_dir/polar/boat_A35.csv \
  --wind-nc "$QTVLM_SAMPLE_DATA/ec_1p/WIND_PRES_2025061100_f0.nc" \
  --wind-nc "$QTVLM_SAMPLE_DATA/ec_1p/WIND_PRES_2025061100_f3.nc" \
  --wind-nc "$QTVLM_SAMPLE_DATA/ec_1p/WIND_PRES_2025061100_f6.nc" \
  --start 15,109 --end 15.2,109.2 \
  --start-time 2025-06-10T23:55:00Z \
  --angle-step 10 --max-isochrones 40 \
  --out sail.json
```

**5. 查看气象/浪向数据**

```bash
uv run qtvlm-route validate --uniform-wind 10,0 \
  --wave-nc "$QTVLM_SAMPLE_DATA/海浪/SEA_WAVE_HEIGHT_20261008.nc" \
  --wave-direction-nc "$QTVLM_SAMPLE_DATA/海浪/SEA_WAVE_DIRECTION_20261008.nc"
```

注意：

- `ec_1p`、`smoc_1p`、`海浪` 日期互不重叠，不能拼成同一时刻的完整风/流/浪场；
- `--polar` 与 `--ship-model`/`--ship-config` 不能混用，混用会退出码 2；
- 商船模型必须在配置中显式提供 `max_speed`。

### 6.4 输出 JSON

在结果顶层增加：

```json
{
  "propulsion": {
    "type": "speed_power",
    "is_sail": false,
    "service_speed": 12.0,
    "max_speed": 14.0,
    "weather": {"type": "table", "table": "data/weather_factor.csv"},
    "sea_margin": 0.15,
    "mode": "service"
  }
}
```

用途：复盘、对比不同模型、排查“为什么速度是这个值”。

---

## 7. 路由改造(Router changes)

### 7.1 构造函数

`IsochroneRouter.__init__`：

```python
def __init__(..., propulsion: PropulsionModel | None = None,
             polar: Polar | None = None, ...):
    self.propulsion = propulsion or SailPolarModel(polar)
```

保留 `polar` 作为兼容别名；内部不再直接使用 `self.polar`。

### 7.2 快速模型 `_polar_speed`

当前：

```python
limit = self.polar.bvmg_up(ws)
...
```

改为：

```python
if self.propulsion.is_sail:
    # 保持现有 BVMG cos 缩放
    ...
return self.propulsion.speed(
    ws, twa,
    wave_height=wave_height,
    wave_dir=wave_dir,
    heading=cap,
)
```

商船直接返回 `speed()`，不做 `cos` 缩放。

### 7.3 路线模块 `_calculate_time_route`

当前逻辑：

- BVMG 选择最近舷角；
- `polar.speed(ws, twa)`；
- `speed_loss_on_tack`。

改为：

```python
if self.propulsion.is_sail:
    # 保持现有 BVMG + tack loss
else:
    cap = target_bearing
    bs = self.propulsion.speed(
        ws, twa,
        wave_height=wave_height,
        wave_dir=wave_dir,
        heading=cap,
    )
```

商船不换舷、不应用 `speed_loss_on_tack`。

### 7.4 到达半径与剪枝

- `_arrival_check`：`radius = self.propulsion.max_speed * 1.1 * dt/60`
- `_remove_crossed_segments`：`max_dist_px = self.propulsion.max_speed * 2 * max_dt/60 * px_per_nm`

商船 `max_speed` **必须在配置中显式提供**（工厂校验必填）。取值可以是：

- 服务航速 × 1.1；
- 最大功率航速；
- 运营允许的最大航速。

不再使用隐式默认值，避免到达半径/剪枝静默偏差。

### 7.5 浪高与浪向(first version required)

- 现有 `wave_at()` 返回浪高，`_limits_ok` 用于浪高限制；
- 第一版需要同时加载浪向：`wind.py` 新增 `wave_direction_at()`，或让 `WaveField` 返回 `(height, direction)`；
- `load_wave` 支持传入 `SEA_WAVE_HEIGHT` 与 `SEA_WAVE_DIRECTION` 两个文件；
- `_advance` / `_calculate_time_route` 采样浪高和浪向后，把 `wave_height`、`wave_dir`、`heading` 传入 `propulsion.speed()`；
- 模型内部计算 `wave_rel = abs(wrap180(wave_dir - heading))`；
- `SEA_WAVE_DIRECTION` 是来向（from direction），单位为度；不要和船首向混淆。

### 7.6 海流

保持现有逻辑：

```python
sog, cog = calculate_sum_vect(cap, bs, A360(current_angle + 180), current_speed)
```

推进模型的 `speed()` 只返回对水速度；不要在这里再次加流。

---

## 8. 文件与模块规划(Files and modules)

建议新增：

```text
qtvlm_router/
├── propulsion.py          # 协议、SailPolarModel、ConstantSpeedModel、SpeedPowerModel、WeatherFactorModel、WeatherAdjustedModel、create_propulsion
├── hydrodynamics.py       # H2–H5 后续：ResistanceModel、EngineModel、EnvironmentForceModel、HydrodynamicsModel
```

若后续模型增多，可拆为：

```text
qtvlm_router/propulsion/
├── __init__.py
├── base.py                # Protocol
├── sail.py                # SailPolarModel
├── constant.py            # ConstantSpeedModel
├── speed_power.py         # SpeedPowerModel
├── weather.py             # WeatherFactorModel
└── factory.py             # create_propulsion
```

第一版优先单文件 `propulsion.py`，减少模块跳转；超过约 400 行再拆包。

修改：

| 文件 | 修改 |
|---|---|
| `qtvlm_router/router.py` | 构造函数、`_polar_speed`、`_advance`、`_calculate_time_route`、`_arrival_check`、`_remove_crossed_segments` |
| `qtvlm_router/cli.py` | `--ship-model`、`--ship-config`、模型加载、`--polar` 兼容/冲突检查 |
| `qtvlm_router/io.py` | JSON 输出增加 `propulsion` 元数据 |
| `qtvlm_router/params.py` | 可选增加 `ship_type`、`service_speed`、`engine_power`（或放在 propulsion 配置中） |
| `qtvlm_router/wind.py` | 增加浪向采样（第一版必需） |
| `qtvlm_router/README.md` | 更新命令与配置示例 |
| `qtvlm_router/__init__.py` | 导出推进模型（可选） |

---

## 9. 兼容性与迁移(Compatibility and migration)

### 9.1 帆船兼容

- `--polar` → `SailPolarModel`；行为与当前一致；
- `Polar` 类保留，不删除；
- 现有测试应保持通过（当前 29 个）。

### 9.2 分阶段实施

| 阶段 | 内容 | 验证 |
|---|---|---|
| P1 | `propulsion.py` 协议 + `SailPolarModel`；`IsochroneRouter` 接受 `propulsion`，保留 `polar` 别名 | 现有帆船路由结果不变；测试通过 |
| P2 | `ConstantSpeedModel` + 工厂 + CLI `--ship-model/--ship-config` | 常数速度路线；BVMG 关闭；单元测试 |
| P3 | `SpeedPowerModel` + 曲线插值 + 海况裕度 | 速度-功率路线；曲线/边界测试 |
| P4 | `WeatherFactorModel` + `WeatherAdjustedModel` + 表格插值 + 浪向采样（`SEA_WAVE_DIRECTION`） | “常数+气象”“速度-功率+气象”路线；因子/浪向测试 |
| P5 | JSON `propulsion` 元数据、文档与示例配置 | 集成测试与输出 schema 校验 |

> 实现状态(implementation status)：P1–P5 已完成；H2–H5 与 P6–P10 尚未实现。

### 9.3 回滚策略

- 若商船模型出现问题，`--polar` 仍走 `SailPolarModel`，不依赖新代码；
- `create_propulsion` 对未知类型直接报错，不静默回退；
- JSON 增加字段不破坏旧消费者（schema v1 可保持，或升 v2 并记录）。

---

## 10. 测试计划(Test plan)

### 10.1 单元测试

- `ConstantSpeedModel`：任意 TWS/TWA 返回固定服务航速；`max_speed` 正确；BVMG 返回 0/180。
- `SpeedPowerModel`：曲线插值、边界夹取、海况裕度、`mode=service`/`power`。
- `WeatherFactorModel`：表格插值、越界夹取、缺测返回 1.0、factor 夹取、相对浪向 `wave_rel` 计算。
- `WeatherAdjustedModel`：乘法组合、`max_speed` 继承、`is_sail=False`。
- `SailPolarModel`：包装 `Polar` 后结果与原实现一致。
- `create_propulsion`：合法/非法配置、类型选择、CLI 冲突处理。

### 10.2 集成测试

- 同一风场/海流下：
  - `sail_polar` 与当前版本结果一致（回归）；
  - `constant` 速度恒定（叠加海流后 SOG 变化）；
  - `speed_power + weather` 随 TWS/浪高/相对浪向变化；
  - BVMG 在商船模式下不生效；
  - `max_speed` 影响到达半径/剪枝但不改变航向逻辑。
- CLI：
  - `--ship-config` 读取 TOML；
  - `--polar` 旧用法；
  - `--polar` + `--ship-model` 冲突退出码 2；
  - JSON `propulsion` 字段 schema 校验。

### 10.3 质量门禁

```bash
uv run ruff check .
uv run ruff format --check .
uv run mypy qtvlm_router
uv run pytest -v --tb=short
```

---

## 11. 验收标准(Acceptance criteria)

- [ ] 现有 `--polar` 帆船路由结果与改造前一致（回归测试）。
- [ ] `--ship-model constant` 可运行，船速为服务航速，BVMG 关闭。
- [ ] `--ship-model speed_power` 可按功率曲线得到静水航速，并支持 `sea_margin`。
- [ ] 气象修正可叠加在常数或速度-功率模型上，`factor` 可配置边界；第一版使用 TWS/TWA + 浪高 + 相对浪向。
- [ ] `max_speed` 在商船配置中显式提供，并正确用于到达半径和 `maxDist`。
- [ ] 商船模式不应用 BVMG 和 `speed_loss_on_tack`。
- [ ] 海流只叠加一次，未在推进模型中重复计入。
- [ ] JSON 输出包含 `propulsion` 元数据。
- [ ] 新增单元测试与集成测试通过，现有测试保持通过（当前 29 个）。
- [ ] README/示例配置与新 CLI 一致。

---

## 12. 风险与决策(Risks and decisions)

### 12.1 风险

| 风险 | 影响 | 缓解 |
|---|---|---|
| 气象修正表质量不足 | 商船 ETA 偏差大 | 先支持常数/速度-功率，无表时 `factor=1.0` 并记录 warning |
| 浪向数据质量/坐标 | 相对浪向计算错误 | 统一浪向为来向（度）；用 `wrap180` 计算相对浪向；测试顶浪/顺浪 |
| `max_speed` 选择不当 | 到达半径/剪枝偏差 | 商船配置显式 `max_speed`，工厂校验必填 |
| 商船速度与 TWA 无物理关系 | 误用帆船极曲线 | 工厂拒绝 `sail_polar` 与商船参数混用；CLI 冲突报错 |
| 未来多目标 | 当前路由只优化 ETA | 第一版仅 ETA；多目标协议与扩展见第 15 节，另立项实施 |
| 数据单位/坐标不一致 | 速度/浪高数量级错误 | 统一节、米、度；加载时校验并 `trace` |

### 12.2 已确认决策(Confirmed decisions)

| 项目 | 决策 |
|---|---|
| 主模型(primary models) | 同时支持常数服务航速与速度-功率曲线；P2 先落常数，P3 补速度-功率 |
| 气象修正(weather) | 第一版使用 TWS/TWA + 浪高 + 相对浪向；加载 `SEA_WAVE_DIRECTION` |
| 优化目标(objective) | 第一版**仅优化 ETA**；油耗/成本/多目标接口按第 15 节后续扩展 |
| `--polar` | 保留兼容入口；帆船行为不变 |
| `max_speed` | 商船配置中**显式提供**，工厂校验必填；帆船使用 `Polar.max_speed` |
| 主机模式(engine mode) | 速度-功率模型默认 `mode=service`，可配置 `mode=power`；不实现转速闭环 |
| 浪向(wave direction) | 第一版接入，用于气象阻力修正；`wave_rel = abs(wrap180(wave_dir - heading))` |
| 水动力学(hydrodynamics) | 长期逐步、阶段性地完整实现；第一版交付 H1 工程速度模型，H2–H5 后续推进 |

**实施输入(implementation inputs，非阻塞)**：

- 商船服务航速、最大航速和速度-功率曲线；
- 气象修正表（含 TWS/TWA、浪高、相对浪向和修正系数）；
- 修正系数合理范围（默认 `[0.3, 1.1]`）；
- `SEA_WAVE_DIRECTION` 文件路径与时间范围。

---

## 13. 代码位置索引(Code map)

| 现有/计划 | 位置 |
|---|---|
| 极曲线 | `qtvlm_router/polar.py::Polar` |
| 推进协议（新增） | `qtvlm_router/propulsion.py::PropulsionModel` |
| 帆船适配器（新增） | `qtvlm_router/propulsion.py::SailPolarModel` |
| 常数模型（新增） | `qtvlm_router/propulsion.py::ConstantSpeedModel` |
| 速度-功率（新增） | `qtvlm_router/propulsion.py::SpeedPowerModel` |
| 气象修正（新增） | `qtvlm_router/propulsion.py::WeatherFactorModel` |
| 组合模型（新增） | `qtvlm_router/propulsion.py::WeatherAdjustedModel` |
| 工厂（新增） | `qtvlm_router/propulsion.py::create_propulsion` |
| 静水阻力/推进（后续 H2） | `qtvlm_router/hydrodynamics.py::ResistanceModel`、`EngineModel`（计划） |
| 环境力（后续 H3） | `qtvlm_router/hydrodynamics.py::EnvironmentForceModel`（计划） |
| 完整耦合（后续 H4） | `qtvlm_router/hydrodynamics.py::HydrodynamicsModel`（计划） |
| 快速模型限速 | `qtvlm_router/router.py::IsochroneRouter._polar_speed` |
| 快速模型推进 | `qtvlm_router/router.py::IsochroneRouter._advance` |
| 路线模块 | `qtvlm_router/router.py::IsochroneRouter._calculate_time_route` |
| 到达半径 | `qtvlm_router/router.py::IsochroneRouter._arrival_check` |
| 剪枝上限 | `qtvlm_router/router.py::IsochroneRouter._remove_crossed_segments` |
| CLI | `qtvlm_router/cli.py::cmd_route`、`build_parser` |
| JSON 输出 | `qtvlm_router/io.py::result_to_dict` |
| 浪高采样 | `qtvlm_router/wind.py::GridField.wave_at` |
| 参数 | `qtvlm_router/params.py::RoutageParams` |
| 目标函数（后续） | `qtvlm_router/objective.py::RouteObjective`（计划） |

---

## 14. 评审结论与下一步(Review outcome and next steps)

已确认(confirmed)：

1. 第一版同时支持 `constant` 与 `speed_power`，帆船保持 `sail_polar`；
2. 气象修正使用 TWS/TWA + 浪高 + 相对浪向，第一版加载 `SEA_WAVE_DIRECTION`；
3. 优化目标仅 ETA，油耗/成本最优后续单独立项；
4. 保留 `--polar` 兼容入口；
5. 商船 `max_speed` 在配置中显式提供；
6. 速度-功率默认 `mode=service`，支持切换到 `mode=power`；
7. 目标函数第一版仍为 ETA；多目标扩展接口和后续阶段见第 15 节；
8. 水动力学求解器按 1.4 节 H1–H5 逐步、阶段性地完整实现；第一版只交付 H1。

下一步(next steps)：按第 9 节 P1–P5 实施，每阶段运行质量门禁并保持现有 21 个测试通过。P1 只做接口与帆船包装，确保零行为变化；P2/P3 再接入商船模型；P4 完成气象修正和浪向；P5 补输出与文档。多目标函数作为 P6–P10 后续扩展，水动力学的 H2–H5 作为独立阶段推进，均不阻塞第一版。当前实现已通过 29 个测试。

---

## 15. 目标函数扩展(Objective functions — future extension)

### 15.1 当前目标(Current objective)

当前路由只优化 **ETA（预计到达时间）**：

- `router.py::IsochroneRouter._arrival_check` 选择 `calculate_time_route` 时间最小的到达点；
- `router.py::IsochroneRouter._calculate_time_route` 返回相对秒数；
- `RouteResult.final_eta` 输出到达时间；
- 不计算燃油、成本或风险。

第一版保持该行为不变。以下为后续多目标扩展设计，不进入 P1–P5。

### 15.2 目标函数接口(Objective protocol)

建议新增 `qtvlm_router/objective.py`：

```python
from dataclasses import dataclass
from typing import Protocol


@dataclass
class RouteMetrics:
    eta_seconds: float
    fuel_kg: float | None = None
    cost: float | None = None
    distance_nm: float | None = None
    risk: float | None = None


class RouteObjective(Protocol):
    name: str

    def score(self, metrics: RouteMetrics) -> float:
        """标量化目标；Pareto 目标可不使用。"""
        ...

    def better(self, a: RouteMetrics, b: RouteMetrics) -> bool:
        """a 是否优于 b。"""
        ...

    def feasible(self, metrics: RouteMetrics) -> bool:
        """是否满足约束（deadline/budget 等）。"""
        ...
```

候选目标：

| 目标 | 类 | 说明 |
|---|---|---|
| 最短 ETA | `EtaObjective` | 当前行为，`score=eta_seconds` |
| 最小燃油 | `FuelObjective` | `score=fuel_kg`，需要 `fuel_rate()` |
| 加权 | `WeightedObjective` | `w_eta*eta_norm + w_fuel*fuel_norm + ...` |
| 截止时间 | `DeadlineObjective` | ETA ≤ deadline 下最小燃油 |
| 预算约束 | `BudgetObjective` | 燃油 ≤ budget 下最小 ETA |
| Pareto | `ParetoObjective` | 维护 `(eta, fuel)` 非支配前沿，不标量化 |

### 15.3 路由集成(Router integration)

- `IsochroneRouter.__init__` 增加 `objective: RouteObjective | None`，默认 `EtaObjective()`；不传时行为完全不变。
- `_arrival_check`：从“最小时间”改为“按 objective 选择”；返回候选的 `RouteMetrics`。
- `_calculate_time_route`：保留为 ETA 包装；新增 `_calculate_route_metrics` 返回 ETA、燃油、成本等。
- `_route_module`：标量目标每个点保留一个 label；Pareto 目标每个点保留非支配 label 列表。
- `compute`：最终选择用 `objective.better`；未到达回退点按 objective 惩罚值选择。
- `RouteResult` 增加 `objective`、`metrics`、`pareto_front` 字段。
- 几何剪枝/清理仍按现有逻辑；目标函数只影响候选选择、到达判定和最终结果，避免影响几何安全约束。

### 15.4 配置与 CLI(Configuration and CLI)

```toml
[objective]
type = "eta"                  # eta | fuel | weighted | deadline | budget | pareto
weights = {eta = 1.0, fuel = 0.0}
eta_norm = 3600.0
fuel_norm = 1000.0
deadline = "2026-10-12T00:00:00Z"
fuel_budget = 5000.0
```

CLI：

- `--objective {eta,fuel,weighted,deadline,budget,pareto}`，默认 `eta`；
- `--eta-weight` / `--fuel-weight` 等；
- `--deadline` / `--fuel-budget`；
- 选择 `fuel`/`weighted`/`pareto` 时，推进模型必须实现 `power()`/`fuel_rate()`，否则报错；
- 帆船模型默认只允许 `eta`/`distance`/`risk`，燃油目标无意义。

### 15.5 输出(Output)

保持默认 ETA 输出兼容；多目标时增加：

```json
{
  "objective": {"type": "weighted", "weights": {"eta": 0.7, "fuel": 0.3}},
  "metrics": {"eta_seconds": 123456, "fuel_kg": 3210.0, "cost": 12840.0},
  "pareto_front": [
    {"metrics": {"eta_seconds": 120000, "fuel_kg": 3800.0}, "route": []},
    {"metrics": {"eta_seconds": 130000, "fuel_kg": 3000.0}, "route": []}
  ]
}
```

- `pareto_front` 只在 `type=pareto` 时输出；
- 多目标输出可能需要 `schema_version` 升到 2；
- 单目标 `eta` 保持 schema v1。

### 15.6 分阶段(Phases)

| 阶段 | 内容 | 验证 |
|---|---|---|
| P6 | `objective.py` 协议 + `EtaObjective`；路由接入但默认不变 | 现有 ETA 结果逐点一致 |
| P7 | `power()`/`fuel_rate()` + `FuelObjective` + `WeightedObjective` + CLI | 燃油/加权目标；权重测试 |
| P8 | `DeadlineObjective` / `BudgetObjective` 约束 | 约束可行性与边界 |
| P9 | `ParetoObjective` + 多路径输出 | 非支配性/小规模完整性 |
| P10 | 性能/内存优化、文档与示例 | 大规模等时线基准 |

### 15.7 测试与验收(Tests and acceptance)

- `EtaObjective` 与当前实现逐点一致（回归）。
- `WeightedObjective` 随权重变化，权重为 1/0 时退化为 ETA/燃油。
- `FuelObjective` 使用 `fuel_rate()`，速度-功率模型燃油随功率单调。
- `DeadlineObjective` 满足 ETA ≤ deadline；`BudgetObjective` 满足 fuel ≤ budget。
- `ParetoObjective` 小规模用例前沿非支配且完整；大规模有节点/内存上限。
- 多目标不改变几何剪枝、海岸/障碍检查和海流叠加。

### 15.8 待确认问题(Open questions)

1. 第二个目标优先做 **燃油** 还是 **成本/风险**？
2. 燃油模型数据：SFOC 曲线、燃油类型、主机低负荷限制？
3. 约束优先（deadline/budget）还是加权优先？
4. 多目标输出是否升 `schema_version: 2`，还是新增向后兼容字段？
5. 帆船是否只允许 ETA/距离目标，商船才启用燃油/成本目标？

