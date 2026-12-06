# qtvlm_router

qtVlm 等时线(isochrone)天气路由的 Python 重实现，命令行(CLI)优先，不依赖 Qt/GUI；可作为库(library)、命令行工具(CLI)或子进程(subprocess)嵌入其他项目。

算法参考(algorithm reference)：[`docs/isochrone-routing-analysis.md`](../docs/isochrone-routing-analysis.md)。

## 安装与同步(Setup)

```bash
cd <repository-root>
uv sync
# 可选 NetCDF 样例数据支持(optional NetCDF sample data):
uv sync --extra netcdf       # xarray + scipy + h5netcdf/h5py
# 可选 GRIB 支持(optional GRIB):
uv sync --extra grib         # cfgrib + xarray
```

## 快速开始(Quick start：合成风场(synthetic wind))

```bash
uv run qtvlm-route route \
  --uniform-wind 10,0 \
  --polar base_dir/polar/boat_A35.csv \
  --start 0,0 --end 0,0.5 \
  --start-time 2025-01-01T00:00:00Z \
  --out route.json
```

`--start` / `--end` 使用 `LAT,LON`；时间为 ISO-8601 UTC。

## 时间参数与气象数据(--start-time and data time)

**问题(Question)**：`--start-time` 是否依赖气象数据(meteorological data)的时间？

**结论(Answer)**：

- NetCDF/GRIB 风场(wind field)：**是(yes)**。`--start-time` 必须落在风场有效时间范围(valid time range)内，且整条路由不能超出风场结束时间。
- 合成均匀风场(`--uniform-wind`)：**否(no)**。`UniformWind` 默认时间范围是 `0` 到 `1e18`，不依赖气象数据。

**规则(Rules)**：

| 项目(Item) | 说明(Behavior) |
|---|---|
| 起点 ETA(start ETA) | `start_eta = start_time + vac_len`（普通路由；pivot 不加），默认 `vac_len = 300 s`，因此第一个风场采样在 `start_time + 5 min`。 |
| 风场时间范围(wind time range) | 只在 `[min_time, max_time]` 内插值；越界返回 `None`，起点预采样(pre-sample)失败会产生 `no live parent points` / 未到达。 |
| 路由结束时间(route end time) | 每轮检查 `eta + dt*60 <= wind.max_time`，超出则提前停止；只加载 `f0`–`f6` 时最多算约 6 小时。 |
| 海流(current) | 超出 `smoc_1p` 时间范围时按无流处理，不报错。 |
| 浪高(wave height) | 超出 `海浪` 时间范围时跳过浪高限制检查，不报错。 |
| 自动对齐(auto alignment) | 不会自动取整到 GRIB 时次(forecast step)；若要让首条等时线(isochrone)落在首个预报时次，设 `start_time = 首个有效时间 - vac_len`。 |

**示例(Example)**：`ec_1p` 首个有效时间 `2025-06-11T00:00:00Z`，使用 `--start-time 2025-06-10T23:55:00Z`，起点 ETA 正好是 `2025-06-11T00:00:00Z`。

**当前行为(Current behavior)**：没有显式的 `--start-time` 越界错误；越界通常表现为退出码(exit code) `3`（未到达）或 `no live parent points` 警告。

代码路径(code path)：`router.py::_make_start`、`_presample`、`compute`；`wind.py::_GridInterp._time_bracket`。

## 工作流(Workflow)

图示对应 `qtvlm_router/router.py`：数据加载(data loading)、等时线扩张(isochrone expansion)、清理(cleanup)、路线模块(route module)修正、到达(arrival)与输出(output)。

```mermaid
flowchart TD
    A["命令行(CLI): qtvlm-route route<br/>或 Python API"] --> B["路由参数(RoutageParams)<br/>TOML / JSON / CLI"]
    B --> C["极曲线(Polar.load)<br/>TWA/TWS → 船速(boat speed)"]
    C --> D["风场(wind field)<br/>ec_1p / GRIB / uniform"]
    D --> E["可选海流(current)<br/>smoc_1p"]
    D --> F["可选浪高(wave height)<br/>SEA_WAVE_HEIGHT"]
    E --> G["等时线路由器(IsochroneRouter)"]
    F --> G
    G --> H["起点等时线(start isochrone)<br/>eta = start_time + vac_len"]
    H --> I["父点预扫描(parent pre-scan)<br/>采样风/流，淘汰无效点"]
    I --> J["航向扇(heading fan)<br/>capArrival ± angleRange/2"]
    J --> K["快速推进(quick advance)<br/>2 子步，最佳VMG(BVMG)，海流(current)"]
    K --> L["过滤(filters)<br/>三角形(triangle) / 形状(shape) / 风(wind) / 浪(wave) / 海岸(coast) / 障碍(barrier)"]
    L --> M["清理(cleanup)<br/>去折叠(folds) → 形状(shape) → 尾流(wake) → 抽稀(epuration) → 平滑(smooth)"]
    M --> N{"启用路线模块(use_route_module)?"}
    N -->|"是(yes)"| O["VAC 积分(VAC integration)<br/>缩放重试(scaled retry) + 牛顿法(Newton)"]
    N -->|"否(no)"| P["保留快速点(keep quick points)"]
    O --> Q["构建下一条等时线(build next isochrone)<br/>eta, isoIndex, isBroken"]
    P --> Q
    Q --> R{"到达(arrival)?<br/>半径(radius) + 直线无阻挡(clear line) + ≤ 1 步(step)"}
    R -->|"否(no)"| S{"停止(stopped)?<br/>最大等时线(max isochrones) / 时间范围(time range) / 无存活点(no live points)"}
    S -->|"否(no)"| I
    S -->|"是(yes)"| T["返回最近点(return closest point)<br/>arrived = false"]
    R -->|"是(yes)"| U["回溯父链(reconstruct parent chain)<br/>追加终点(append arrival)"]
    U --> V["输出(write)<br/>JSON / GeoJSON / CSV"]
    T --> V
```

**中文简述(Summary)**

1. **输入(input)**：合并参数(parameters)，加载极曲线(polar)、风场(wind field)；可选的 `smoc_1p` 海流(current)和 `海浪` 浪高(wave height)会一并加载。
2. **起点与迭代(start and iteration)**：以 `start_time + vac_len` 建立第一条等时线(isochrone)；每轮先预采样(pre-sample)风/流，再从父点(parent point)向航向扇(heading fan)派生子点，双步推进(quick advance)并按三角形(triangle)、形状(shape)、风速(wind speed)、浪高(wave height)、海岸(coastline)、障碍(barrier)过滤。
3. **清理(cleanup)**：去折叠(fold removal) → 形状/相交检查(shape/intersection check) → 尾流剪枝(wake pruning) → 抽稀(epuration) → 平滑(smoothing)。
4. **修正与到达(correction and arrival)**：启用路线模块(route module)时按 VAC 积分并用牛顿法(Newton)修正到恰好一个时间步(time step)；满足到达半径(arrival radius)且直线无阻挡则回溯父链(parent chain)，否则在达到等时线上限(isochrone limit)、风场时间耗尽(time range exhausted)或无存活点(no live points)时返回最近点(closest point)。
5. **输出(output)**：JSON（默认）、GeoJSON 或 CSV。

### 每轮清理顺序(Per-iteration cleanup order)

清理顺序(cleanup order)很重要；改变顺序会改变最终得到的等时线(isochrone)。

```mermaid
flowchart LR
    A["去折叠(removeCrossedSegments)"] --> B["形状/相交检查(checkIsoCrossing)"]
    B --> C["尾流剪枝(pruneWake)<br/>到达最近(arrival closest)"]
    C --> D["抽稀(epuration)<br/>超额 50%(excess)"]
    D --> E["平滑(smoothing)<br/>2 遍(passes)"]
    E --> F["路线模块(route module)<br/>启用时(if enabled)"]
    F --> G["末次抽稀(epuration)<br/>剩余超额(remaining excess)"]
    G --> H["构建等时线(build isochrone)"]
```

**中文简述(Summary)**：每轮严格按上述顺序执行；顺序变化会改变抽稀结果和最终路径(route)。

## 帆船动力模型(Sailboat propulsion model)

推进模型(propulsion model)决定“船速”，风/流采样、位移合成和等时线(isochrone)逻辑不变。当前已实现：

- 帆船极曲线(`SailPolarModel`)
- 商船常数服务航速(`ConstantSpeedModel`)
- 商船速度-功率曲线(`SpeedPowerModel`)
- 气象阻力修正(`WeatherFactorModel` / `WeatherAdjustedModel`)

以下先说明帆船模型，再说明商船模型、配置与 CLI。

### 当前模型(Current model)

- 输入：TWS（节）、TWA（度，按绝对值对称）；输出船速（节）。
- 极曲线文件：首行 `TWA\TWS`，首列 TWA，其余列为 TWS；缺 0 节/0° 时会自动补齐。
- BVMG：预计算每个 TWS 的最佳上风/下风角；快速模型用 `cos` 比例缩放船速，路线模块(route module)把航向改到最近的可航行舷角。
- 海流(current)：不包含在极曲线中；`_advance` 和 `_calculate_time_route` 用 `calculate_sum_vect` 把海流叠加到船速上。
- 换舷损失(tack loss)：`RoutageParams.speed_loss_on_tack`，只在路线模块中生效。
- engine 回退：`Polar.speed` 支持 `engine`、`min_speed_for_engine`、`speed_with_engine`，但路由当前调用时默认关闭。

### 代码位置(Code map)

| 功能(Function) | 位置(Location) |
|---|---|
| 极曲线加载与格式 | `qtvlm_router/polar.py::Polar.load` |
| 双线性船速查表 | `qtvlm_router/polar.py::Polar._speed` |
| 船速接口（含可选 engine 回退） | `qtvlm_router/polar.py::Polar.speed` |
| 最大船速（到达半径/剪枝上限） | `qtvlm_router/polar.py::Polar.max_speed`；`router.py::_arrival_check`、`_remove_crossed_segments` |
| 最佳 VMG 角 | `qtvlm_router/polar.py::Polar._precompute_bvmg`、`bvmg_up`、`bvmg_down` |
| 快速模型限速 | `qtvlm_router/router.py::IsochroneRouter._polar_speed` |
| 快速模型推进/海流叠加 | `qtvlm_router/router.py::IsochroneRouter._advance` |
| 路线模块转向/速度/换舷损失 | `qtvlm_router/router.py::IsochroneRouter._calculate_time_route` |
| 换舷损失参数 | `qtvlm_router/params.py::RoutageParams.speed_loss_on_tack` |
| CLI 极曲线参数 | `qtvlm_router/cli.py::cmd_route`（`--polar`、`--polar-efficiency`） |
| 输出 SOG | `qtvlm_router/model.py::VlmPoint.speed` → `qtvlm_router/io.py::route_point_dict` |

### 商船也需要极曲线吗?(Do cargo ships need a polar?)

**短答(Short answer)**：

- 帆船(sailboat)：**需要(yes)**。极曲线(polar)是核心动力模型，船速强依赖 TWS/TWA。
- 商船/货船(cargo ship)：**不需要帆船极曲线(no)**。帆船极曲线按 TWA/TWS 查船速，不适合商船；商船速度主要由服务航速(service speed)、主机功率(engine power)、吃水/排水量(draft/displacement)、气象阻力(weather resistance)、海流(current)和运营限制决定。

商船可选的速度模型(speed model)：

| 模型(Model) | 说明(Description) | 是否需要帆船极曲线 |
|---|---|---|
| 常数服务航速(constant service speed) | 全程使用固定服务航速，最简单 | 否(no) |
| 速度-功率曲线(speed-power curve) | 按主机负荷/油耗确定静水航速(calm-water speed) | 否(no) |
| 气象阻力修正(weather factor) | 在静水航速上乘以风/浪相对方向的修正系数 | 否(no)，可用二维性能表(performance table)但不是帆船极曲线 |
| 帆船极曲线(polar) | 按 TWS/TWA 查船速 | 是(yes)，仅适合帆船 |

**当前实现(Current implementation)**：`IsochroneRouter` 接受 `propulsion`（`PropulsionModel`）；`--polar` 仍映射到 `SailPolarModel`，商船模型通过 `--ship-model` / `--ship-config` 选择。实现位于 `qtvlm_router/propulsion.py`。海流(current)仍由路由器用 `calculate_sum_vect` 单独叠加，推进模型不重复计流。

### 商船/货船实现(Implemented cargo ship models)

已实现(implemented)：

- `PropulsionModel` 协议与 `create_propulsion()` 工厂；
- `SailPolarModel`（包装现有 `Polar`）、`ConstantSpeedModel`、`SpeedPowerModel`；
- `WeatherFactorModel` 与 `WeatherAdjustedModel`（常数/速度-功率 + 气象修正）；
- `IsochroneRouter` 按 `is_sail` 分支：商船跳过 BVMG 和换舷损失；
- CLI `--ship-model`、`--ship-config`、`--wave-direction-nc`；
- JSON 输出新增 `propulsion` 元数据。

最小接口(minimal interface)：

- `max_speed: float`：最大船速（节），用于到达半径和 `maxDist` 剪枝。
- `speed(tws, twa, *, wave_height, wave_dir, heading) -> float`：返回船速（节）。
- `bvmg_up(tws)` / `bvmg_down(tws)`：帆船专用；商船返回 `0` / `180`。
- `describe()`：输出模型元数据。

CLI 示例：

```bash
# 商船：常数服务航速
uv run qtvlm-route route --uniform-wind 10,0 \
  --ship-config examples/ship_constant.toml \
  --start 0,0 --end 0,0.5 \
  --start-time 2025-01-01T00:00:00Z --out route_cargo.json

# 商船：速度-功率 + 气象修正
uv run qtvlm-route route --uniform-wind 10,0 \
  --ship-config examples/ship_speed_power.toml \
  --start 0,0 --end 0,0.5 \
  --start-time 2025-01-01T00:00:00Z --out route_cargo.json
```

**没有实测功率曲线时**：可使用三次方经验回退 `P(v) = P_ref * (v / V_ref)^3`，但必须提供参考航速和参考功率：

```bash
uv run qtvlm-route route --uniform-wind 10,0 \
  --ship-config examples/ship_speed_power_cubic.toml \
  --start 0,0 --end 0,0.5 \
  --start-time 2025-01-01T00:00:00Z --out route_cubic.json
```

实测/试航功率曲线优先；三次方只适合初步 ETA 估算，海况裕度和气象修正仍独立叠加。

详细实现方案见 [`docs/cargo-ship-model-implementation-plan.md`](../docs/cargo-ship-model-implementation-plan.md)。

### 统一支持多种速度模型(Supporting multiple speed models)

推荐用 **组合(composition)** 而不是在路由主循环里写 `if ship_type == ...`。每个模型只实现同一个推进协议(propulsion protocol)，由工厂(factory)按配置选择。

#### 1. 统一推进协议(Propulsion protocol)

```python
class PropulsionModel(Protocol):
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
    ) -> float: ...
    def bvmg_up(self, tws: float) -> float: ...
    def bvmg_down(self, tws: float) -> float: ...
    def describe(self) -> dict: ...
```

- `max_speed`：到达半径和 `maxDist` 剪枝使用。
- `speed()`：返回船速（节）；商船可忽略 TWA，帆船用极曲线。
- `is_sail`：决定是否启用 BVMG 限角和换舷损失；商船为 `False`。
- `bvmg_up/down`：帆船实现；商船返回 `0` / `180`，或由 `is_sail` 短路。
- 可选扩展 `power()` / `fuel_rate()`，用于未来“最小油耗”目标。

#### 2. 适配器与组合(Adapters and composition)

| 模型(Model) | 类(Class) | 输入(Input) | 实现(Implementation) |
|---|---|---|---|
| 常数服务航速 | `ConstantSpeedModel` | `service_speed` | `speed()` 直接返回服务航速 |
| 速度-功率曲线 | `SpeedPowerModel` | 功率曲线 `P(v)`、主机负荷 | 由功率反查静水航速(calm-water speed) |
| 气象阻力修正 | `WeatherFactorModel` | 相对风速/风向、浪高、修正表或回归 | `factor(weather)`，返回修正系数 |
| 帆船极曲线 | `SailPolarModel` | TWS/TWA | 包装现有 `Polar`，实现 BVMG |
| 组合模型 | `WeatherAdjustedModel(base, weather)` | 任意静水速度模型 + 气象模型 | `base.speed() * weather.factor()` |

关键点：**任何静水速度模型都可以叠加气象修正**，所以“常数 + 气象”“速度-功率 + 气象”都不需要改路由代码。

#### 3. 配置与工厂(Config and factory)

```toml
[propulsion]
type = "speed_power"          # constant | speed_power | sail_polar
service_speed = 12.0
max_speed = 14.0
power_curve = [[6.0, 3000], [10.0, 7000], [12.0, 9000], [14.0, 13000]]

[propulsion.weather]
type = "table"                # none | table
table = "examples/weather_factor.csv"
factor_min = 0.3
factor_max = 1.1

[wave]
height_nc = "path/to/SEA_WAVE_HEIGHT.nc"
direction_nc = "path/to/SEA_WAVE_DIRECTION.nc"
```

`create_propulsion(config)` 根据 `type` 返回模型；CLI 增加 `--ship-model` / `--ship-config`，保留 `--polar` 作为帆船快捷方式（等价于 `SailPolarModel(Polar.load(...))`）。

#### 4. 路由集成点(Integration points)

- `IsochroneRouter.__init__` 接受 `propulsion`，保留 `polar` 作为兼容别名。
- `router.py::IsochroneRouter._polar_speed`：`is_sail` 为真时走 BVMG，否则直接 `propulsion.speed()`。
- `router.py::IsochroneRouter._calculate_time_route`：商船跳过 BVMG 和换舷逻辑。
- `router.py::IsochroneRouter._arrival_check`、`_remove_crossed_segments`：使用 `propulsion.max_speed`。
- `router.py::IsochroneRouter._advance` / `_calculate_time_route`：海流仍由 `calculate_sum_vect` 单独叠加，推进模型不重复计流。
- 若推进模型需要浪高/相对浪向，路由已有 `wave_at` 采样；需要把返回值传入 `speed()`。

#### 5. 兼容与测试(Compatibility and tests)

- `--polar` 映射到 `SailPolarModel`，现有帆船行为不变。
- 新增 `propulsion.py` 单元测试：常数模型、速度-功率插值、气象修正乘法、组合模型、商船 BVMG 关闭。
- 路由集成测试分别覆盖：`constant`、`speed_power + weather`、`sail_polar`。
- JSON 输出增加 `propulsion` 元数据（类型、服务航速、是否启用气象修正）。

完整实现方案(implementation plan)见 [`docs/cargo-ship-model-implementation-plan.md`](../docs/cargo-ship-model-implementation-plan.md)。

## 调试跟踪(Tracing)

设置环境变量 `QTVLM_TRACE=1`（也支持 `true` / `yes` / `on`）后，核心函数会向 stderr 打印关键参数：数据加载、极曲线(polar)加载、路由迭代与候选数、清理(cleanup)、路线模块(route module)、到达判定(arrival)和输出。默认静默，不影响 stdout 的 JSON/GeoJSON/CSV。

```bash
QTVLM_TRACE=1 uv run qtvlm-route route --config examples/route.toml
```

## 使用本地 NetCDF 样例数据(Using the local NetCDF sample data)

气象样例数据(meteorological sample data)位于
`~/project/routedb_bottomup/data/气象`（见分析文档第 8.9 节）。各数据集(datasets)日期不同，请分别使用，不要假设它们能组成同一时刻同步的(synchronized)风/流/浪场(wind/current/wave fields)。

```bash
export QTVLM_SAMPLE_DATA="$HOME/project/routedb_bottomup/data/气象"
```

`uv sync --extra netcdf` 会安装 `xarray`、`scipy`、`h5netcdf` 和 `h5py`。经典 NetCDF(classic NetCDF，`ec_1p`、`海冰`)用 `scipy` 读取；NetCDF4/HDF5（`smoc_1p`、`海浪`）用 `h5netcdf`/`h5py` 读取。单独的 `uv sync --extra netcdf4` 仅用于系统已安装 NetCDF4 头文件/库的环境。

| 数据集(Dataset) | 用途(Role) | 命令行选项(CLI option) |
|---|---|---|
| `ec_1p/` | 10 米风场(10 m wind) | `--wind-nc` |
| `smoc_1p/` | 表层海流(surface current，东向/北向文件) | `--current-nc`（重复两次） |
| `海浪/` | 有效波高(significant wave height) | `--wave-nc` + `--max-wave-height` |
| `海冰/` | 海冰(sea-ice)字段，暂非路由输入 | 用 xarray 查看 |
| `台风/` | 台风(typhoon)路径/预报场景 | 查看 JSON |
| `寒潮/` | 天气预警(weather alerts) | 查看 JSON/CSV |

### 1. 风场(Wind): `ec_1p`

```bash
uv run qtvlm-route route \
  --wind-nc "$QTVLM_SAMPLE_DATA/ec_1p/WIND_PRES_2025061100_f0.nc" \
  --wind-nc "$QTVLM_SAMPLE_DATA/ec_1p/WIND_PRES_2025061100_f3.nc" \
  --wind-nc "$QTVLM_SAMPLE_DATA/ec_1p/WIND_PRES_2025061100_f6.nc" \
  --polar base_dir/polar/boat_A35.csv \
  --start 15,109 --end 15.2,109.2 \
  --start-time 2025-06-10T23:55:00Z \
  --out route_wind.json
```

### 2. 海流(Current): `smoc_1p`

`smoc_1p` 将东向(eastward)和北向(northward)速度存放在两个文件，需同时传入：

```bash
uv run qtvlm-route route \
  --uniform-wind 10,0 \
  --current-nc "$QTVLM_SAMPLE_DATA/smoc_1p/WATER_EASTWARD_SPEED_20250428.nc" \
  --current-nc "$QTVLM_SAMPLE_DATA/smoc_1p/WATER_NORTHWARD_SPEED_20250428.nc" \
  --polar base_dir/polar/boat_A35.csv \
  --start 15,109 --end 15.2,109.2 \
  --start-time 2025-04-27T23:55:00Z \
  --out route_current.json
```

当有覆盖同一时间范围(time range)的风场数据时，把 `--uniform-wind` 换成 `--wind-nc`。

### 3. 海浪(Waves): `海浪`

```bash
uv run qtvlm-route route \
  --uniform-wind 10,0 \
  --wave-nc "$QTVLM_SAMPLE_DATA/海浪/SEA_WAVE_HEIGHT_20261008.nc" \
  --max-wave-height 6 \
  --polar base_dir/polar/boat_A35.csv \
  --start 15,109 --end 15.2,109.2 \
  --start-time 2026-10-07T23:55:00Z \
  --out route_wave.json
```

`--max-wave-height 6` 启用浪高限制(wave limit)；默认值 `100` 表示关闭。样例数据中还有 `SEA_WAVE_PERIOD`（周期，period）和 `SEA_WAVE_DIRECTION`（波向，wave direction），但路由(router)不使用。

### 4. 海冰(Sea ice): `海冰`

海冰(sea ice)目前不是路由字段(routing field)；可用 xarray 查看，或后续作为障碍(obstacle)/危险区(danger area)输入：

```bash
uv run python - <<'PY'
import os
import xarray as xr

p = os.path.expanduser(
    "~/project/routedb_bottomup/data/气象/海冰/"
    "glo12_rg_1d-m_20250505-20250505_2D_fcst_R20250505.nc"
)
ds = xr.open_dataset(p, engine="scipy")
print(ds[["usi", "vsi", "ist", "zos"]])
ds.close()
PY
```

### 5. 台风与寒潮场景(Typhoon and cold-wave scenarios): `台风` / `寒潮`

这些是场景/告警(scenario/alert)数据，不是风/流/浪场(wind/current/wave fields)：

```bash
uv run python - <<'PY'
import json
import os

base = os.path.expanduser("~/project/routedb_bottomup/data/气象")
storm = json.load(open(os.path.join(base, "台风", "20251201.json")))["data"]["202533W"]
print(storm["baseInfo"])
print("forecast sets:", len(storm["forecastSets"]), "history points:", len(storm["historyPoint"]))

alerts = json.load(open(os.path.join(base, "寒潮", "2026-05-08.json")))
print("alerts:", len(alerts), "first:", alerts[0])
PY
```

### 用 `validate` 查看字段(Inspect fields with `validate`)

```bash
uv run qtvlm-route validate \
  --wind-nc "$QTVLM_SAMPLE_DATA/ec_1p/WIND_PRES_2025061100_f0.nc"

uv run qtvlm-route validate --uniform-wind 10,0 \
  --current-nc "$QTVLM_SAMPLE_DATA/smoc_1p/WATER_EASTWARD_SPEED_20250428.nc" \
  --current-nc "$QTVLM_SAMPLE_DATA/smoc_1p/WATER_NORTHWARD_SPEED_20250428.nc"

uv run qtvlm-route validate --uniform-wind 10,0 \
  --wave-nc "$QTVLM_SAMPLE_DATA/海浪/SEA_WAVE_HEIGHT_20261008.nc"
```

- `ec_1p` 是经典 NetCDF(classic NetCDF)：`xarray` + `scipy` 即可。
- `smoc_1p` 海流(current)和 `海浪` 波浪(waves)是 NetCDF4/HDF5；`h5netcdf`/`h5py`（包含在 `netcdf` extra 中）无需系统 NetCDF 库即可读取。
- `--wind-nc`、`--current-nc`、`--wave-nc`、`--wave-direction-nc` 都接受单个文件、通配符(glob)或目录(directory)，且可重复传入。
- 商船气象修正需要浪高和浪向：`--wave-nc` + `--wave-direction-nc`；只有浪高时气象修正会退化为不修正。

TOML 配置示例(TOML example)见 [`examples/route.toml`](../examples/route.toml)：

```bash
uv run qtvlm-route route --config examples/route.toml
```

## 气象数据字段参考(Meteorological data reference)

本节记录本地样例数据中的字段(fields)/属性(attributes)、路由(router)实际使用哪些字段，以及如何使用。各数据集(datasets)相互独立，日期不重叠(do not overlap)。

### 通用处理(Common handling)

| 项目(Item) | 处理方式(Behavior) |
|---|---|
| 时间(Time) | xarray 将 `time` 解码为 `datetime64`；`_times_epoch` 转为 UTC epoch 秒。 |
| 空间(Space) | 四角伪 Hermite(pseudo-Hermite)双线性(bilinear)；不做空间外推(extrapolation)。 |
| 时间插值(Time interpolation) | 相邻两个记录之间线性插值(linear interpolation)。 |
| 矢量方向(Vector direction) | `atan2(-u, -v)`，单位为度，即气象学“来向(from)”。 |
| 矢量模长(Vector magnitude) | `hypot(u, v)` 与 U/V 分开插值(HYBRID-like)。 |
| 风/流单位(Wind/current units) | m/s → 节(knots) × `1.9438445`；气压保持 Pa，温度保持 K。 |
| 海浪单位(Wave units) | 必要时 cm → m；样例数据已是米(m)。 |
| 缺测角点(Missing corners) | 四个角点中任一为 NaN，`sample()` 返回 `None`。 |
| 读取器(Readers) | 经典 NetCDF 用 `scipy`；NetCDF4/HDF5 用 `h5netcdf` + `h5py`。 |

### `ec_1p` — 10 米风场(10 m wind)

文件(Files)：`WIND_PRES_2025061100_f*.nc`（65 个预报时次(forecast steps)，`f0`–`f240`）。
维度(Dimensions)：`time=1, latitude=181 (-90..90), longitude=360 (-180..179)`。
时间(Time)：`seconds since 1970-01-01`；每个文件一个验证时间(verification time)。
格式(Format)：经典 NetCDF/COARDS。

| 变量(Variable) | 单位(Units) | 是否使用(Used?) | 用途(Usage) |
|---|---|---|---|
| `UGRD_10maboveground` | m/s | 是(yes) | 纬向风(zonal wind) → 节(knots)；方向来自 U/V |
| `VGRD_10maboveground` | m/s | 是(yes) | 经向风(meridional wind) → 节(knots) |
| `UGRD_100maboveground`, `VGRD_100maboveground` | m/s | 否(no) | 仅提供，非路由输入 |
| `PRES_meansealevel` | Pa | 否(no) | 路由(router)不使用 |
| `TMP_2maboveground` | K | 否(no) | 路由(router)不使用 |

用法(Usage)：`load_ec_wind` 拼接文件、将 m/s 转为节(knots)，构建 `GridField`；`IsochroneRouter._presample`、`_advance`、`_calculate_time_route` 调用 `sample()`。

### `smoc_1p` — 表层海流(surface current)

文件(Files)：`WATER_EASTWARD_SPEED_20250428.nc` 与 `WATER_NORTHWARD_SPEED_20250428.nc`（分开存放）。
维度(Dimensions)：`time=241, depth=1, latitude=171 (-80..90), longitude=360 (-180..179)`；`depth=0.494 m`（表层(surface)，正方向向下）。
时间(Time)：`hours since 1950-01-01 00:00:00`，`calendar=gregorian`。

| 变量(Variable) | 单位(Units) | 是否使用(Used?) | 用途(Usage) |
|---|---|---|---|
| `WATER_EASTWARD_SPEED` | m/s | 是(yes) | 海流 U 分量(current U component) |
| `WATER_NORTHWARD_SPEED` | m/s | 是(yes) | 海流 V 分量(current V component) |
| `depth` | m | 仅表层(surface only) | `load_smoc_current` 使用第一层(first level) |

用法(Usage)：`load_smoc_current` 跳过不含目标分量的文件，构建 `GridField(..., as_current=True)`；路由(router)在 `_presample` 和 `_calculate_time_route` 中调用 `current()`。海流先与风合成用于极曲线(polar)查表，再用 `calculate_sum_vect(cap, BS, A360(current_angle + 180), current_speed)` 叠加到船体运动(boat motion)。

### `海浪` — 海浪(waves)

文件(Files)：`SEA_WAVE_HEIGHT_20261008.nc`、`SEA_WAVE_PERIOD_20261008.nc`、`SEA_WAVE_DIRECTION_20261008.nc`。
维度(Dimensions)：`time=81, latitude=681 (-80..90, ~0.0833°), longitude=1440 (-180..179.9167, ~0.0833°)`。
时间(Time)：`hours since 1950-01-01`，`calendar=gregorian`。
部分变量使用 `scale_factor`/`add_offset` 打包(packed)，并有 `_FillValue=-32767`；xarray 会自动解码(decode)。

| 变量(Variable) | 单位(Units) | 是否使用(Used?) | 用途(Usage) |
|---|---|---|---|
| `SEA_WAVE_HEIGHT` | m | 是(yes) | 在 `_limits_ok` 中与 `--max-wave-height` 比较 |
| `SEA_WAVE_PERIOD` | s | 否(no) | 样例中存在，路由不使用 |
| `SEA_WAVE_DIRECTION` | degree (from) | 否(no) | 样例中存在，路由不使用 |

用法(Usage)：`load_wave` 构建 `ScalarGrid`；当 `max_wave_height < 100` 且采样浪高超过上限时，`IsochroneRouter._limits_ok` 拒绝该候选(candidate)。默认 `100` 表示关闭检查。

### `海冰` — 海冰(sea ice)

维度(Dimensions)：`time=1, latitude=171 (-80..90, 1°), longitude=360 (-180..179.9167, 1°)`。
时间(Time)：`hours since 1950-01-01 00:00:00`；经典 NetCDF(classic NetCDF)；`_FillValue=9.96921e+36`。

| 变量示例(Variable examples) | 单位(Units) | 是否使用(Used?) | 含义(Meaning) |
|---|---|---|---|
| `usi`, `vsi` | m/s | 否(no) | 海冰东向/北向速度(sea-ice eastward/northward velocity) |
| `ist` | °C | 否(no) | 海冰表面温度(sea-ice surface temperature) |
| `zos` | m | 否(no) | 海面高度(sea surface height) |
| `tob`, `sob` | °C, 1e-3 | 否(no) | 底层温度/盐度(bottom temperature/salinity) |
| `mlotst` | m | 否(no) | 混合层深度(mixed-layer depth) |

文件名还包含 `siage`、`sithick`、`sisnthick`。海冰目前不是路由输入(routing input)，计划用于未来的障碍(obstacle)/危险区(danger area)约束。

### `台风` — 台风场景(typhoon scenario)

`台风/20251201.json` 的 `data` 以风暴编号(storm ID)为键（样例为 `202533W`）：

- `baseInfo`：`beginTime`、`cName`、`eName`、`stormID`、`year`。
- `forecastSets`：列表，包含 `reportTime`、`source`、`forecastPoints`。
- `historyPoint`：历史观测点(observed points)列表。
- 点字段(Point fields)：`lat`、`lon`、`maxsp`、`minp`、`power`、`pressure`、`radius34`、`radius50`、`radius64`、`direction`、`speed`、`strong`；预报点使用 `forecast_time`，历史点使用 `reporttime` 和四象限半径(quadrant radii，如 `r34_ne`)。
  目前路由(router)不使用；它是用于避开危险区(dangerous areas)的场景输入(scenario input)，不是风场(wind field)。

### `寒潮` — 天气预警(weather alerts)

`寒潮/2026-05-08.json` 是 JSON 数组(JSON array)（样例 1240 条预警(alerts)），字段包括 `date_time`、`event`、`issued_time`、`severity`、`urgency`、`certainty`、`country`、`area_description`、`region`、`category`、`severity_rank`。`2026-05-08_alerts.csv` 包含相同列(columns)。目前路由(router)不使用；它是告警/场景(alert/scenario)输入。

### CSV 与 NPZ 伴随文件(CSV and NPZ companions)

`*_long.csv` 是长表(long table)：`time,latitude,longitude,value`（海流/海冰可能多一列 `depth`）。各数据集的 `time` 单位不同：`ec_1p` 用 epoch 秒；`smoc`、`海浪`、`海冰` 用 `hours since 1950-01-01`。命令行(CLI)的 NetCDF 适配器(adapter)不读取这些文件。

`*_cube.npz` 是 `numpy.savez` 立方体(cube)，键(keys)为 `time`、`latitude`、`longitude`、`value`（海流另有 `depth`）。多数是区域子集(regional subsets)（`ec_1p`/`smoc_1p`：15–42°N, 105–130°E，28×26；`海浪`：同区域更高分辨率(higher resolution)，109×101）；`海冰` 是全球 1°（171×360）。完整字段(full fields)请用 `.nc` 文件。命令行(CLI)不读取 NPZ 立方体。

### 路由消费字段汇总(What the router consumes)

| 数据集(Dataset) | 消费字段(Consumed fields) | 路由角色(Router role) |
|---|---|---|
| `ec_1p` | `UGRD_10maboveground`、`VGRD_10maboveground` | 风场采样(wind sample)，用于极曲线(polar)查表和路线模块(route module) |
| `smoc_1p` | `WATER_EASTWARD_SPEED`、`WATER_NORTHWARD_SPEED`（表层） | 海流采样(current sample)，与风场和船体运动(boat motion)合成 |
| `海浪` | `SEA_WAVE_HEIGHT` | 可选浪高限制(optional wave-height limit) |
| `海冰` | 无(none) | 未来障碍/危险区输入(future obstacle/danger input) |
| `台风`, `寒潮` | 无(none) | 场景/告警输入(scenario/alert input) |

代码路径(code path)：`wind.py` 适配器(adapters) → `GridField`/`ScalarGrid` → `sample()`/`current()`/`wave_at()` → `IsochroneRouter._presample`、`_advance`、`_calculate_time_route`、`_limits_ok`。

## 输出结果参考(Output reference)

默认输出是 JSON 文档(document)（`schema_version: 1`）。下表说明每个字段(field)；所有时间均为 ISO-8601 UTC，距离为海里(nautical miles)，速度为节(knots)，角度为度(degrees)。

### 顶层字段(Top-level fields)

| 字段(Field) | 说明(Description) | 类型/单位(Type / unit) |
|---|---|---|
| `schema_version` | 输出结构版本(output schema version)，当前为 1 | int |
| `params` | 本次运行生效的参数快照(effective parameter snapshot) | object |
| `propulsion` | 推进模型元数据(propulsion metadata)：类型、是否帆船、服务/最大航速、气象修正等 | object |
| `start` | 起点对象(start point) | object |
| `start.lat` | 起点纬度(start latitude) | degree |
| `start.lon` | 起点经度(start longitude) | degree |
| `start.eta` | 起点预计到达时间(start ETA) | ISO-8601 UTC |
| `arrival` | 终点对象(arrival point) | object |
| `arrival.lat` | 终点纬度(arrival latitude) | degree |
| `arrival.lon` | 终点经度(arrival longitude) | degree |
| `final_eta` | 到达时间(final ETA)；未到达时为最后一条等时线时间(last-isochrone time) | ISO-8601 UTC |
| `arrived` | 是否在一个时间步(time step)内到达终点 | bool |
| `isochrones` | 生成的等时线条数(number of isochrones) | int |
| `warnings` | 警告或失败原因列表(warnings or failure reasons) | string[] |
| `route` | 路径点数组(route point array)，从起点到终点 | object[] |

### `route[]` 点字段(item fields)

| 字段(Field) | 说明(Description) | 类型/单位(Type / unit) |
|---|---|---|
| `index` | 路径点序号(point index)，从 0 开始 | int |
| `lat` | 纬度(latitude) | degree |
| `lon` | 经度(longitude) | degree |
| `eta` | 该点预计到达时间(estimated time of arrival) | ISO-8601 UTC |
| `sog` | 快速模型对地速度(quick-model SOG)；未设置（哨兵值，sentinel）时为 `null` | knot |
| `cog` | 相对父点的航迹向(course over ground from parent) | degree |
| `twa` | 真风角(true wind angle，绝对值)；无风时为 `null` | degree |
| `tws` | 真风速(true wind speed) | knot |
| `current_speed` | 流速(current speed)；无流时为 `null` | knot |
| `current_dir` | 流向（来向，current from direction）；无流时为 `null` | degree |
| `dist_arrival` | 到终点的直线（大圆，great-circle）距离，不是剩余航程 | nautical mile |

### `params` 参数对象(`RoutageParams`)

| 字段(Field) | 说明(Description) | 类型/单位(Type / unit) |
|---|---|---|
| `angle_range` | 航向扇总张角(heading-fan full width)；>=180 时按 179 计算 | degree |
| `angle_step` | 航向扇步长(heading-fan step) | degree |
| `time_step_less24` | 24 小时内或接近终点的时间步(time step) | minute |
| `time_step_more24` | 24 小时后的时间步(time step) | minute |
| `explo` | 抽稀目标中允许的额外点数(extra points in thinning target) | count |
| `use_route_module` | 是否用 VAC 积分修正候选(enable route-module correction) | bool |
| `use_converge` | 是否在接近终点时收窄扇区(narrow fan near arrival) | bool |
| `check_coast` | 是否检查海岸线(check coastlines) | bool |
| `check_line` | 是否检查障碍线(check barriers) | bool |
| `visible_only` | 仅保留视口内点(viewport-only filtering)；当前实现不参与过滤，默认 false | bool |
| `use_shape_iso` | 是否用凸包近似已扫过区域剪枝(convex-hull swept-area pruning) | bool |
| `routage_ortho` | 用大圆距离/方位(great-circle metrics)；当前实现固定按大圆处理 | bool |
| `speed_loss_on_tack` | 换舷速度损失系数(tack speed-loss factor)；1.0 表示无损失 | ratio |
| `hole_mode_any_rejection` | 任一候选被拒即全扇区重试(retry full fan on any rejection) | bool |
| `max_pres` | 上风最大风速(maximum upwind TWS) | knot |
| `max_portant` | 下风最大风速(maximum downwind TWS) | knot |
| `min_pres` | 上风最小风速(minimum upwind TWS) | knot |
| `min_portant` | 下风最小风速(minimum downwind TWS) | knot |
| `max_wave_height` | 浪高上限(wave-height limit)；>=100 关闭检查 | metre |
| `prune_wake_angle` | 尾流剪枝楔角(wake-pruning wedge angle) | degree |
| `max_isochrones` | 最大等时线条数(maximum isochrone count) | count |
| `vac_len` | VLM VAC 时长(VAC length) | second |
| `start_time` | 路由开始时间(route start time) | epoch second |
| `is_pivot` | 是否为 pivot 路由(pivot route) | bool |

### GeoJSON 输出(`--format geojson`)

| 字段(Field) | 说明(Description) | 类型/单位(Type / unit) |
|---|---|---|
| `type` | 固定为 `Feature` | string |
| `geometry.type` | 固定为 `LineString` | string |
| `geometry.coordinates` | 路径点数组(route points)，每项为 `[lon, lat]` | number[][] |
| `properties.arrived` | 是否到达(arrival reached) | bool |
| `properties.final_eta` | 到达时间(final ETA) | ISO-8601 UTC |
| `properties.isochrones` | 等时线条数(isochrone count) | int |
| `properties.warnings` | 警告列表(warning list) | string[] |

### CSV 输出(`--format csv`)

| 列(Column) | 说明(Description) | 单位(Unit) |
|---|---|---|
| `index` | 路径点序号(point index) | count |
| `lat` | 纬度(latitude) | degree |
| `lon` | 经度(longitude) | degree |
| `eta` | 预计到达时间(estimated time of arrival) | ISO-8601 UTC |
| `sog` | 对地速度(speed over ground) | knot |
| `cog` | 航迹向(course over ground) | degree |
| `tws` | 真风速(true wind speed) | knot |
| `twa` | 真风角(true wind angle) | degree |

### 退出码(Exit codes)

| 退出码(Code) | 说明(Description) |
|---|---|
| `0` | 成功到达(route computed and arrived) |
| `2` | 参数或输入数据错误(argument or input-data error) |
| `3` | 已计算但未到达(route computed but arrival not reached) |
| `4` | 没有生成任何路径点(no route points produced) |

## 作为库使用(Library use)

```python
from qtvlm_router import IsochroneRouter, Polar, RoutageParams
from qtvlm_router.wind import UniformWind

polar = Polar.load("base_dir/polar/boat_A35.csv")
params = RoutageParams(
    start_time=1_735_689_600,  # 2025-01-01T00:00:00Z
    angle_step=10,
    max_isochrones=40,
)
router = IsochroneRouter(
    params,
    polar,
    UniformWind(10, 0),
    start_lon=0,
    start_lat=0,
    arrival_lon=0.5,
    arrival_lat=0,
)
result = router.compute()
print(result.arrived, result.final_eta, len(result.points))
```

`IsochroneRouter` 接受可选的 `current=` 海流(current)、`wave=` 海浪(waves)、`coast=` 海岸线(coastline)、`barriers=` 障碍(barriers)、`projection=` 投影(projection)和 `progress=` 进度回调(progress callback)。海岸线/障碍集合可由 GeoJSON 构建：

```python
from qtvlm_router.obstacles import load_geojson_obstacles

barriers = load_geojson_obstacles("barriers.geojson")
```

## 子命令(Subcommands)

| 命令(Command) | 用途(Purpose) |
|---|---|
| `qtvlm-route route ...` | 计算路由并写出 JSON/GeoJSON/CSV(compute and write) |
| `qtvlm-route validate --wind-nc ... --polar ...` | 打印数据/时间/网格元数据(print data/time/grid metadata) |
| `qtvlm-route polar-info --polar boat.csv` | 打印极曲线表元数据(print polar metadata) |

退出码(exit codes)见上方“输出结果参考(Output reference)”。

## 已实现与未实现(Implemented / not yet implemented)

已实现(Implemented)：

- 正向单次路由(forward single route)：等时线扇(isochrone fan)、双步快速推进(two-step quick advance)、最佳VMG(BVMG)/cos 限速(speed limiting)、海流矢量叠加(current vector addition)、风/流重采样(wind/current resampling)。
- 收敛(convergence)、三角形/邻点剪枝(triangle/neighbour pruning)、凸包形状剪枝(convex-hull shape pruning)、风速/浪高限制(wind/wave limits)、GeoJSON 海岸线/障碍检查(coastline/barrier checks)、尾流剪枝(wake pruning)、去折叠(crossed-segment removal)、抽稀(epuration)、平滑(smoothing)、断段标记(broken-segment marking)。
- VAC 路线模块(route module)（`calculate_time_route`、缩放重试(scaling retry) + 牛顿修正(Newton correction)）。
- 到达检测(arrival detection)与父链回溯(parent-chain reconstruction)。
- 命令行优先配置(CLI-first configuration)、JSON/GeoJSON/CSV 输出、合成均匀风场(synthetic uniform fields)、经典/HDF5 NetCDF 适配器(adapters)、可选 cfgrib 适配器。

尚未实现(Not yet implemented，详见分析文档第 7 节)：

- 反向等时线(inverse isochrones)/最晚出发包络(latest-departure envelopes)（`showIsoRoute`）。
- 备选路由(alternative routes)、多段路由(multi-routage)、枢轴路由(pivot routes)、`convertToRoute`/航点(POI)导出。
- 屏幕空间 `shapeIso`/尾流几何(wake geometry)的逐像素一致(parity)：Python 版使用固定离屏墨卡托投影(off-screen Mercator) + 凸包近似(convex-hull approximation)。
- 仅图形界面(GUI)的选项(GUI-only options)（`visibleOnly`、`autoZoom`、显示开关）有意关闭；`hole_mode_any_rejection` 默认 false 以提升性能。

## 开发与测试(Develop and test)

```bash
uv run pytest -v --tb=short
uv run ruff check .
uv run mypy qtvlm_router
```

单元测试(unit tests)位于 `tests/unit/`；CLI/集成测试(integration tests)位于 `tests/integration/`。测试使用合成极曲线(synthetic polar)、均匀风场(uniform wind)和 GeoJSON/线段障碍(segment barrier)，不需要本地样例数据(sample data)。
