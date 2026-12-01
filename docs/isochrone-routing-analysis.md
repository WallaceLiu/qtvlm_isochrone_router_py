# qtVlm 等时线法（Isochrone Method）实现分析

> **用途**：作为用 Python 重新实现 qtVlm 等时线路由的独立规范。文中给出算法流程、公式、参数默认值、单位约定与源码位置；不要求复刻 Qt GUI。
>
> **实现形态**：Python 重实现优先命令行（CLI），不提供 UI；核心算法与 CLI 解耦，便于迁移/嵌入到其他项目。Qt/GUI 与绘图机制仅作为算法背景说明。具体设计与无 UI 适配见 [8.8](#88-命令行优先无-ui)。
>
> **源码基线**：qtVlm 3.4（2013 快照），`src/routage.cpp` 共 5146 行。所有 `文件:行号` 均指该快照，源码演进后行号可能漂移。
>
> **样例数据**：`~/project/routedb_bottomup/data/气象`（本地气象样例，含 `ec_1p`/`smoc_1p`/`海浪`/`海冰`/`台风`/`寒潮`；详见 [8.9](#89-气象样例数据本地)）。
>
> **Python 实现**：`qtvlm_router/`（CLI：`qtvlm-route`；用法见 `qtvlm_router/README.md`；实现状态见 [8.10](#810-当前-python-实现状态)）。
>
> **说明**：本文基于源码静态分析整理，未运行原程序；公式与常量均按源码转写，原实现中明显的历史遗留行为会在"陷阱"中标注。

---

## 目录

1. [概述与定位](#1-概述与定位)
2. [坐标、单位与基础几何](#2-坐标单位与基础几何)
3. [参数与时间步](#3-参数与时间步)
4. [数据结构与等时线树](#4-数据结构与等时线树)
5. [主流程](#5-主流程)
6. [核心子算法](#6-核心子算法)
7. [衍生模式](#7-衍生模式)
8. [Python 重实现建议](#8-python-重实现建议)
9. [源码索引](#9-源码索引)
10. [验证清单与单轮算例](#10-验证清单与单轮算例)

---

## 1. 概述与定位

### 1.1 等时线法原理

等时线法把"从起点出发、经过相同时间可达的位置"离散成一条条**等时线**（isochrone），逐时间步向前扩张，直到抵达终点：

- **时间离散**：固定时间步 Δt（默认前 24 小时 30 分钟、之后 60 分钟）。同一条等时线上的所有点共享同一 ETA。
- **空间离散**：每条等时线是一组 `vlmPoint`，不是连续曲线。每个点通过 `origin` 指针连接到上一条等时线上的父点，形成一棵以起点为根的树。
- **可达性**：由船速极曲线（polar）、风/流插值、航向选择共同决定。每个父点向一个航向扇区（默认 ±90°、步长 3°）派生子候选点。
- **筛选**：候选点经过几何剪枝（三角形方向、自交、形状包含）、海岸线/障碍检查、风速/浪高限制，再经点集清理（抽稀、平滑、去折叠）形成下一条等时线。
- **回溯**：到达终点后，从最快到达点沿 `origin` 链回溯，得到最优路径。

qtVlm 的实现有两套并存的运动模型：

| 模型 | 用途 | 时间粒度 | 特点 |
|---|---|---|---|
| **快速模型**（`findPointThreaded`） | 生成等时线候选点 | 一次调用内部走 **2 个时间步**（前瞻），ETA 只记 1 步 | 快，位置略超前；由 route module 修正 |
| **Route module**（`calculateTimeRoute`） | 精确修正每个候选点、到达判定、备选路由评估 | 以 `vacLen`（默认 300 s）为步长积分 | 慢，能处理换舷损失与逐 VAC 转向 |

理解这两者的差异是重实现的关键。

### 1.2 `ROUTAGE` 与 `ROUTE`

- **`ROUTAGE`**（`src/routage.cpp`，约 5100 行）：等时线路由器。输入起点、终点、船、GRIB、开始时间和参数；输出等时线集合、最优路径和 ETA。本文重点。
- **`ROUTE`**（`src/route.cpp`，约 2160 行）：航点顺序模拟器。给定一串 `POI`，按 VBVMG / BVMG / 正交模式逐段模拟，计算 ETA、统计和 `roadMap`。`ROUTAGE::convertToRoute` 可把路由结果转成 `ROUTE`。
- 共享数据结构：`vlmPoint`（路由/航路顶点）、`vlmLine`（绘制折线，同时也是等时线容器）、`Polar`（极曲线）、`Orthodromie`（大圆/恒向线几何）。

### 1.3 输入与输出

**输入**

| 输入 | 说明 |
|---|---|
| 船 `boat` | 极曲线 `Polar`、`vacLen`（VLM 服务器返回，默认 300 s）、`speedLossOnTack`（ROUTAGE 成员） |
| 起点 | 船当前位置、指定 `POI`、或 pivot 点 |
| 终点 | `POI` |
| 开始时间 | UTC `time_t`，必须落在 GRIB 有效期内 |
| 风/流/浪 | `DataManager` 中的 GRIB（10 m 风、MSL 流、可选有效波高） |
| 参数 | 扇区范围/步长、时间步、风速/浪高限制、检查开关、route module、多线程等 |

**输出**

- `isochrones`：每条等时线的点集（含父指针、ETA、风/流、距离指标）。
- `result`：从起点到终点的最优路径（`vlmLine`）。
- `finalEta`：到达时间（UTC）。
- 可选：转换后的 `ROUTE`、备选路由、反向等时线包络。

### 1.4 当前快照的编译开关

- `USE_SHAPEISO` 在 `src/routage.cpp:64` 定义：启用 `shapeIso` / `shapeMiddle` 的构建与包含判断，以及 `findDistancePreviousIso` 剪枝。
- `HAS_ICEGATE`（`routage.cpp:63`）与 `OLD_BARRIER`（`routage.h:45`）被注释：冰门和旧障碍剪枝不参与编译。
- `traceTime` / `debugCount` 只用于手工性能统计，不影响算法。

---

## 2. 坐标、单位与基础几何

### 2.1 约定总表

| 量 | 单位 / 坐标系 | 说明 |
|---|---|---|
| `lon`, `lat` | 度 | 东经、北纬为正 |
| `x`, `y` | 屏幕像素 | 墨卡托投影后坐标，y 轴向下 |
| `eta`, `etaStart`, `finalEta` | `time_t` 秒 | UTC；所有路由时间均为 UTC |
| 时间步 `timeStep*` | 分钟 | 5–600；默认 30/60 |
| `vacLen` | 秒 | VLM 默认 300；反向路由固定步长也用它 |
| 船速 / 风速 / 流速 | 节（kn） | GRIB 的 m/s 在加载时乘 `1.9438445` |
| 距离（大圆模式） | 海里（nm） | `6378.0/1.852` nm/rad |
| 距离（屏幕模式） | 像素 | `routageOrtho=false` 时使用 |
| 方位 / 航向 | 度 | 从北顺时针 0–360，指向（TO） |
| 风向 / 流向 | 度 | **来向（FROM）**：0° 表示从北吹来 |
| 纬度符号 | 北正南负 | 极区阈值 `abs(lat) >= 89.9` 拒绝 |
| 时间基准 | UTC | GUI 显示也按 UTC |

两个坐标系分工明确：

- **运动/位移**：始终在经纬度上计算。
- **海岸线、障碍、三角形方向、`distIso`、尾流剪枝**：使用屏幕像素（`x,y`）。
- 屏幕角与罗盘角的关系：`QLineF::angle = 90 - bearing`（y 向下），代码中多处用 `A360(-line.angle()+90)` 还原方位。

### 2.2 角度工具

```python
def A360(a):
    while a >= 360:
        a -= 360
    while a < 0:
        a += 360
    return a


def A180(a):
    if abs(a) > 180:
        a = 360 + a if a < 0 else a - 360
    return a


def my_diff_angle(a1, a2):
    # 先取绝对值，会丢失符号；原实现如此
    return abs(A360(abs(a1) + 180 - abs(a2)) - 180)


def my_signed_diff_angle(a1, a2):
    return A360(abs(a1) + 180 - abs(a2)) - 180
```

注意：`Util::A360` 用循环归一到 `[0,360)`；`Polar::A360` 只做一次 ±360 修正，二者行为在极端输入下不同。Python 实现建议统一用稳健的取模。

### 2.3 罗盘矢量合成

`Util::calculateSumVect(a1, l1, a2, l2)` 把两个以罗盘方位表示、长度为速度的矢量相加：

```python
def calculate_sum_vect(a1, l1, a2, l2):
    e = l1 * sin(radians(a1)) + l2 * sin(radians(a2))
    n = l1 * cos(radians(a1)) + l2 * cos(radians(a2))
    speed = hypot(e, n)
    bearing = A360(degrees(atan2(e, n)))
    return speed, bearing
```

输入角被当作"指向该方位的矢量"处理；输出 `(speed, bearing)`。

qtVlm 中三个典型用法：

1. **合成风**：`calculateSumVect(windAngle, windSpeed, currentAngle, currentSpeed)`。风、流都是来向；两者同时翻转 180° 不改变相对夹角，因此结果仍按来向解释。物理上这是把风矢量和流矢量直接相加作为用于极曲线的"表面风"，重实现时应保持这一约定或在文档中明确差异。
2. **船 + 流**：`calculateSumVect(cap, BS, A360(currentAngle+180), CS)`。流向来向加 180° 变为流向，与船速矢量相加，得到 `(SOG, COG)`。
3. **路线模拟**中的同类用法（`src/route.cpp`）。

### 2.4 位移公式（非大圆）

`Util::getCoordFromDistanceAngle(lon, lat, distance_nm, heading_deg)`（`src/Util.h:210-237`）采用中纬度平面近似：

```python
def dest_point(lat, lon, heading_deg, distance_nm):
    if abs(lat) >= 89.9:
        return lat, lon
    lat_r = radians(lat)
    lon_r = fmod(radians(lon), 2 * pi)
    hdg = radians(heading_deg)
    d = radians(distance_nm / 60.0)  # 1 海里 ≈ 1 分纬度

    new_lat = lat_r + d * cos(hdg)
    t_lat = (lat_r + new_lat) / 2.0
    new_lon = lon_r + (d * sin(hdg)) / cos(t_lat)

    # 经度归一化到 [-pi, pi]
    return degrees(new_lat), degrees(wrap_pi(new_lon))
```

- **不是大圆终点公式**：纬度变化用 `cos(hdg)`，经度除以平均纬度的余弦。
- 由 `src/Util.h:210-237` 使用；`routage.cpp:117,595,624,656,785` 与 `route.cpp:699` 均调用它。
- `getCoordFromDistanceAngle2` / `getCoordFromDistanceLoxo` 是另两种形式（Mercator/恒向线），主流程未使用。
- Python 若追求与原版逐点一致，应复刻该近似；若追求几何精度，可换大圆终点公式，但路径会有可观测差异。

### 2.5 大圆与恒向线

`Orthodromie`（`src/Orthodromie.cpp:44-73`）提供大圆距离和方位：

```python
def great_circle(lon0, lat0, lon1, lat1):
    dlon = reduce_lng(lon1 - lon0)  # 归一到 [-pi, pi]
    cosang = sin(lat0) * sin(lat1) + cos(lat0) * cos(lat1) * cos(dlon)
    cosang = clamp(cosang, -1.0, 1.0)
    distance_nm = (6378.0 / 1.852) * acos(cosang)  # 约 3443.844 nm/rad

    az = atan2(sin(lon1 - lon0) * cos(lat1), cos(lat0) * sin(lat1) - sin(lat0) * cos(lat1) * cos(lon1 - lon0))
    bearing = A360(degrees(az))
    return distance_nm, bearing
```

注意 `atan2` 里的经度差使用原始差值而不是归一化值（源码如此）。恒向线（loxodrome）用于计算初始大圆方位和自动缩放包围盒：

```
L(lat) = ln(tan(pi/4 + lat/2))
loxo_cap = degrees(atan2(lon1-lon0, L(lat1)-L(lat0)))
q = cos(lat1) 若 |L0-L1|≈0，否则 (lat1-lat0)/(L1-L0)
loxo_dist = sqrt((lat1-lat0)^2 + q^2 * dLon^2) * 6378/1.852
```

### 2.6 屏幕坐标 vs 地理坐标

- 等时线运动、风/流采样、ETA 全在经纬度上进行。
- 海岸线检查（`GshhsReader::crossing`）、障碍检查（`BarrierSet::cross`）、三角形方向剪枝、`distIso`、尾流剪枝使用投影后的屏幕坐标。
- 这意味着**同一算法在不同缩放级别下剪枝结果可能不同**；Python 重实现若没有屏幕投影，需要用等价的几何量（例如经纬度平面近似或真实几何）替代，并在文档中记录差异。

---

## 3. 参数与时间步

### 3.1 `ROUTAGE` 构造函数默认值

构造参数：`ROUTAGE(name, Projection*, DataManager*, QGraphicsScene*, myCentralWidget*)`（`src/routage.cpp:828`）。默认值在 `src/routage.cpp:878-901` 从 `Settings::getSetting` 读取：

| 成员 | 设置键 | 默认值 | 含义 |
|---|---|---|---|
| `angleRange` | `angleRange` | 180° | 航向扇总张角；计算开始时若 ≥180 钳为 179 |
| `angleStep` | `angleStep` | 3° | 扇区步长；有效下限 3° |
| `timeStepLess24` | `timeStepLess24` | 30 min | 前 24 小时/接近终点的时间步 |
| `timeStepMore24` | `timeStepMore24` | 60 min | 24 小时之后的时间步 |
| `explo` | `exploNew` | 40 | 抽稀目标点数中允许的额外点数 |
| `useRouteModule` | `useRouteModule` | true | 启用精确 route module 修正 |
| `useConverge` | `useConverge` | true | 接近终点时对数收窄扇区 |
| `checkCoast` | `checkCoast` | true | GSHHS 海岸线检查 |
| `checkLine` | `checkLine` | true | 障碍线（barrier）检查 |
| `thresholdAlternative` | `thresholdAlternative` | 50% | 备选路由分叉阈值 |
| `nbAlternative` | `nbAlternative` | 0 | 备选路由数量上限 |
| `visibleOnly` | `visibleOnly` | true | 只保留屏幕可见点 |
| `autoZoom` | `autoZoom` | true | 计算前自动缩放 |
| `zoomLevel` | `autoZoomLevel` | 2 | 缩放级别（3→0.1，2→0.5，1→0.8） |
| `maxPres` | `routageMaxPres` | 70 kn | 上风最大风速 |
| `maxPortant` | `routageMaxPortant` | 70 kn | 下风最大风速 |
| `maxWaveHeight` | `routageMaxWaveHeight` | 100 m | 浪高上限；≥100 关闭检查 |
| `minPres` | `routageMinPres` | 0 kn | 上风最小风速 |
| `minPortant` | `routageMinPortant` | 0 kn | 下风最小风速 |
| `pruneWakeAngle` | `routagePruneWake` | 30° | 尾流剪枝楔角；<1° 关闭 |
| `routageOrtho` | `routageOrtho` | true | 用大圆距离/方位（false 用屏幕线） |
| `showBestLive` | `routageShowBestLive` | true | 实时绘制当前最优路径 |
| `colorGrib` | `routageColorGrib` | false | 等时线走廊着色 |
| `showIso` | `routageShowIso` | true | 显示等时线 |
| `useMultiThreading` | — | `idealThreadCount > 1` | QtConcurrent 并行 |
| `speedLossOnTack` | — | 1.0 | route module 换舷速度损失系数 |
| `routeFromBoat` | — | true | 起点取船位 |
| `poiPrefix` | — | `"R"` | 转 ROUTE 时的 POI 前缀 |
| `isoRouteValue` | — | 10e6 | 反向等时线包络参数；对话框会设为 `timeStepMore24` |
| `multiRoutage` | — | false | 多段路由模式 |
| `multiNb` | — | −1 | 剩余段数 |
| `multiDays/Hours/Min` | — | 0/0/0 | 多段路由的出发时间偏移 |
| `width` | — | 3 | 等时线线宽；pen widthF=2 |

补充：

- `angleRange >= 180` 时被钳为 179（`routage.cpp:1352`），避免正对风/正对尾风的退化。
- `maxWaveHeight >= 100` 表示关闭浪高检查（`routage.cpp:1211-1218`）。
- 正常运行结束时（`calculate` 开头，非反向、非新 pivot）会把参数写回 `qtVlm.ini`（`routage.cpp:986-1009`）。

### 3.2 对话框参数与代码默认值的差异

`DialogRoutage` / `Ui/Routage_Editor.ui` 暴露的参数与构造函数默认值不总一致；实际运行时以设置文件和对话框写回的值为准。常见差异：

| 参数 | UI 默认 | 代码默认 | 计算时实际处理 |
|---|---|---|---|
| `angleRange` | 120° | 180° | ≥180 钳 179 |
| `angleStep` | 5° | 3° | 下限 3° |
| `timeStepLess24` | 60 min | 30 min | — |
| `timeStepMore24` | 60 min | 60 min | — |
| `explo` | 2 | 40 | 抽稀目标直接使用 |
| `pruneWakeAngle` | 30° | 30° | 最大 60° |
| `speedLossOnTack` | 100% | 1.0 | 存储为百分比，使用时 /100 |
| `nbAlternative` / `thresholdAlternative` | 0 / 75% | 0 / 50% | "Default" 按钮会把 nbAlter 设为 3、diver 设为 75% |

其他重要 UI 参数：

- 起点：`startFromBoat`（船位）或 `fromPOI`；终点 `toPOI`。
- 开始时间：UTC；VLM 船会被向下取整到 `vacLen` 网格。
- `useVac`：启用 route module，要求等时线之间至少 4 个 VAC。
- `log`：启用 `useConverge`。
- `checkCoast`、`checkLines`、`visibleOnly`、`multi`、`RoutageOrtho`、`showBestLive`、`colorIso`。
- `whatIfUse` / `whatIfDate` / `whatIfWind` / `whatIfTime`：假设场景（风缩放、预报时间平移）。
- 备选路由：`nbAlter`（0–5）、`diver`（0–100%）。
- 多段路由：`multi_routage`、段数、天/时/分偏移。
- 反向等时线：`i_iso`；要求时间步固定（`less24 == more24`）。
- `convRoute`：计算完成后自动转 ROUTE。

### 3.3 时间步 `getTimeStep`

`src/routage.cpp:4126-4138`：

```python
def get_time_step(self):
    if self.timeStepLess24 == self.timeStepMore24:
        return self.timeStepLess24  # 也覆盖反向路由

    if self.arrived:
        step = self.timeStepLess24  # 随后会被下面的 if/else 覆盖，实际无效
    if self.approaching or self.eta - self.etaStart <= 24 * 3600:
        step = self.timeStepLess24
    else:
        step = self.timeStepMore24

    if not self.isPivot and len(self.isochrones) == 1:
        step -= self.boat.vacLen / 60.0  # 首圈扣除一个 VAC

    return step
```

要点：

- `approaching` 在父点预扫描时计算：`(eta - etaStart) * minDist / distStart < 12*3600`，其中 `minDist` 是当前存活点到终点的最小直线距离，`distStart` 是起点到终点的直线距离（`routage.cpp:1377` 附近）。它表示"按直线进度外推，预计 12 小时内可到"。
- 首圈减 `vacLen/60`：默认 30 − 5 = 25 分钟；这使第一条等时线与 VLM 的 VAC 网格对齐。
- 反向路由（`i_iso`）通常令 `timeStepLess24 == timeStepMore24`，从而固定步长并允许时间递减。
- 源码中 `if(arrived) step = timeStepLess24` 被后面的 `if/else` 覆盖，属死赋值；重实现可忽略。

### 3.4 设置持久化

- 所有参数通过 `Settings::getSetting` 从 `qtVlm.ini`（`appFolder["userFiles"]`，IniFormat）读取。
- 每次正常 `calculate()` 开始时写回（`routage.cpp:986-1009`），因此对话框改动会持久化。
- `speedLossOnTackVlm/Real`、`autoConvertToRoute`、`polarEfficiency`、`defaultInterpolation` 等键在别处读取。

---

## 4. 数据结构与等时线树

### 4.1 `vlmPoint`

`src/vlmPoint.h:9-57`，默认值在 `src/vlmPoint.cpp:8-42`。关键字段：

| 字段 | 类型/单位 | 语义 |
|---|---|---|
| `lon`, `lat` | 度 | 位置 |
| `origin` | `vlmPoint*` | 上一条等时线上的父点；起点为 `NULL` |
| `myChildren` | `QList<vlmPoint>` | 子点副本（用于形状构建/回溯辅助） |
| `isStart` | bool | 是否起点 |
| `eta` | `time_t` 秒 | 该点 ETA（UTC） |
| `wind_speed`, `wind_angle` | kn, 度（来向） | 该点用于极曲线的合成风 |
| `current_speed`, `current_angle` | kn, 度（来向） | 流；无流时 `current_speed=-1` |
| `capOrigin` | 度 | 到达该点的实际航迹（COG） |
| `capStart`, `distStart` | 度, nm 或 px | 到起点的方位/直线距离 |
| `capArrival`, `distArrival` | 度, nm 或 px | 到终点的方位/直线距离 |
| `distOrigin` | nm | 父点到该点的距离（大圆） |
| `distIso` | px | 到上一条等时线中线的屏幕最短距离；起点无父等时线 |
| `speed` | kn | 快速模型的 SOG 或哨兵 1e5 |
| `x`, `y` | px | 投影屏幕坐标 |
| `isDead` | bool | 已淘汰 |
| `isBroken` | bool | 与下一个点之间被海岸/障碍断开，或方向突变 |
| `notSimplificable` | bool | 抽稀/转换时受保护 |
| `originNb` | int | 父点在上一条等时线中的序号 |
| `isoIndex` | int | 在本条等时线中的序号 |
| `xP1/yP1`, `xM1/yM1` | px | 父点的右/左邻点（用于三角形剪枝）；哨兵 1e5 |
| `capVmg` | 度 | 预留（当前未用） |
| `foundByNewtonRaphson` | bool | route module 是否用牛顿法命中 |
| `convertionLon/Lat` | 度 | 转 ROUTE 时使用的坐标 |

注意：

- 部分字段在构造时**未初始化**（`wind_angle`、`wind_speed`、`distOrigin`、`distStart`、`capStart`、`x`、`y`、`lonProj`、`latProj`、`routage`）；Python 实现应显式给默认值，避免复用旧值。
- `operator==` 按 `round(lon*1e7)`、`round(lat*1e7)` 比较，即约 1e-7 度精度。
- 点以**值拷贝**存放在 `vlmLine` 中；已完成的等时线列表不再扩容，所以 `origin` 指针保持稳定。Python 建议用索引/对象引用并保持父等时线只读。

### 4.2 `vlmLine`

`src/vlmLine.h/.cpp` 是一个 `QGraphicsWidget`，内部 `QList<vlmPoint> line`。同一类型承担多种角色：

- **当前等时线**：`iso`，父点来源。
- **已完成等时线**：`isochrones` 列表中的每一条。
- **两点段**：`segments` / `i_segments`，用于逐候选绘制。
- **结果路径**：`result`。
- **best-live 路径**：`way`，随计算更新。
- **反向包络**：`isoRoutes` / `alternateRoutes`。

`vlmLine::getPoint(n)` 返回 `&line[n]`；`addVlmPoint` 做值拷贝。等时线在屏幕上用折线连接相邻点；`isBroken` 处断开为多个折线段（`vlmLine.cpp:166-304`）。

### 4.3 等时线列表与父子树

- `isochrones` 是 `QList<vlmLine*>`；`isochrones[0]` 是起点（单点等时线）。
- 每轮生成新等时线后追加；`eta` 全局推进一个时间步。
- 候选点 `P` 的 `origin` 指向父等时线中的点 `m`，`originNb=m`；构建新等时线时设置 `P.isoIndex=n`，并 `P.origin->myChildren.append(P)`。
- 最终路径：从到达点 `P` 开始，沿 `P.origin` 回溯直到 `isStart`（`drawResult`，`routage.cpp:3015-3053`）。
- 反向路由把结果存在 `i_isochrones`；pivot 路由把祖先路径预置到 `result` 后继续计算。

### 4.4 `shapeIso` 与 `shapeMiddle`

`calculateShapeIso`（`routage.cpp:4979-5146`）在每条等时线构建后调用，生成两个屏幕坐标多边形/折线：

- `shapeMiddle`：沿最新等时线的"中线"（跨过 `isBroken` 时通过 `myChildren` 跳到下一条），用于计算 `distIso`。
- `shapeIso`：由左边界、中线、右边界围成的闭合多边形，用于判断候选点是否落入"已覆盖区域"（`containsPoint(..., OddEvenFill)`）。
- `minDist`：最新等时线到出发点（正向为起点，反向为终点）的最小屏幕距离的一半；只把比它更远的点加入 `shapeIso`，避免把近处点误判为已覆盖。

`shapeIso` 是 `USE_SHAPEISO` 剪枝的核心；没有屏幕投影时，Python 可用经纬度平面多边形近似，但要注意高纬度变形。

---

## 5. 主流程

### 5.1 `calculate()`（`routage.cpp:982-1156`）

```python
def calculate(self):
    # 1. 持久化参数（反向/新 pivot 除外）
    # 2. 校验：船、极曲线、DataManager；失败则删除路由
    # 3. 清理船的障碍列表
    # 4. ETA 初始化
    if not self.i_iso:
        self.eta = self.etaStart + self.boat.vacLen  # 普通
        if self.isPivot:
            self.eta = self.etaStart  # pivot 不加 VAC
    else:
        self.i_eta = self.eta

    # 5. 开始时间必须在 GRIB 有效期内
    # 6. 起点：船位 / pivot 点 / fromPOI；终点：toPOI
    # 7. 反向：交换起点与终点，时间递减
    # 8. 自动缩放（可选），然后 slot_calculate()
```

自动缩放（`routage.cpp:1077-1153`）：

- 计算起点到终点的大圆距离 `distance` 和恒向线方位 `loxoCap`。
- `ratio` 由 `zoomLevel` 决定：3→0.1，2→0.5，1→0.8。
- 在 `loxoCap ± 90°` 两个方向、距中点 `ratio*distance/2` 处取四个角，形成包围盒（处理日期变更线）。
- `proj->zoomOnZone(...)`、`setScale(*0.9)`，连接 `projectionUpdated` 到 300 ms 定时器后调用 `slot_calculate`。

### 5.2 `slot_calculate()` 初始化（`routage.cpp:1177-1354`）

- 选择浪高数据类型：`maxWaveHeight < 100` 时优先 `DATA_WAVES_SIG_HGT_COMB`，否则 `DATA_WAVES_MAX_HGT`，层级 `DATA_LV_GND_SURF, 0`。
- `loxoCap = 起点→终点 大圆方位`；`initialDist = 大圆距离`。
- 冻结投影（避免计算期间缩放变化）。
- 创建起点 `vlmPoint`：`isStart=true`，坐标、ETA，`capArrival=loxoCap`，`distArrival=initialDist`，`distStart=0` 等。
- `capOrigin = A360(loxoCap)`；`pivotPoint = 起点`；`isochrones=[起点等时线]`。
- `angleRange >= 180` → 179。
- `realEta = eta`。

### 5.3 每轮迭代的固定顺序

以下顺序不能随意调整，后一步依赖前一步的清理结果：

1. **父点预扫描**（`routage.cpp:1367-1422`）
   - 跳过 `isDead`。
   - 更新 `minDist`、`distStart`；计算 `approaching`。
   - `workEta = point.eta`（whatIf 时加 `whatIfTime*3600`）。
   - 若 `workEta + timeStep*60 > maxDate` 或风插值失败 → 标记 `isDead`。
   - 采样风；采样流；若有流，用 `calculateSumVect` 合成表面风；whatIf 风缩放；反向时风/流 +180°。
   - 把风/流写回父点。
2. **判断是否还有存活点**；`arrivalIsClosest = (minDist < distStart)`。
3. **为每个存活父点生成候选**
   - 选择扇区范围/步长（收敛逻辑）。
   - `calculateCaps` 生成航向列表。
   - 对每个航向创建候选点（继承父点风/流，`origin=父点`）。
   - 设置邻点 `xP1/yP1`、`xM1/yM1`（仅当与终点射线夹角 <60°）。
   - `findPointThreaded` 推进（串行或 QtConcurrent 分块）。
   - 海岸/障碍/风速/浪高/可见性过滤。
   - 若任一候选被拒且不在"洞模式"，用 1°/179° 全扇区重新生成该父点的候选，标记 `hasTouchCoast` 和父点 `notSimplificable`。
4. **清理**（非起点等时线）
   - `removeCrossedSegments()`。
   - 若为空则结束本轮。
   - `checkIsoCrossingPreviousSegments()`。
   - `arrivalIsClosest && !isStart` 时 `pruneWake(pruneWakeAngle)`。
5. **首轮抽稀**：`limit = int(angleRange/angleStep) + explo`；触岸则 `limit = int(limit*1.5)`；若点数超限，`epuration(int((size-limit)*0.5))`。
6. **平滑**（非起点，2 遍；反向 10 遍）。
7. **终检循环**（最多 10 次）
   - 重新检查等时线自交/与上一等时线相交。
   - 若 `useRouteModule` 且尚未完成，对每个点执行 `findRoute` 精确修正；丢弃 dead/重复/出界/穿岸点。
   - 同一父点的子点按三角形方向排序。
   - 再次 `removeCrossedSegments` 与 `checkIsoCrossingPreviousSegments`。
8. **末轮抽稀**：`epuration(size - limit)`。
9. **构建新等时线**（`routage.cpp:2138-2268`）
   - 丢弃 dead 点。
   - 标记 `isBroken`：相邻段穿海岸/障碍、段长 > 平均间距、`|ΔcapArrival|>30°`、`|ΔcapStart|>30°`、`|ΔcapOrigin|>150°`。
   - 点 ETA 设为 `eta ± timeStep*60`，`isoIndex=n`。
   - 追加到父点 `myChildren` 和新等时线。
10. **更新绘制/best-live**：每 4 条等时线调用一次 `slot_drawWay`；`showBestLive` 时更新 `pivotPoint`。
11. **推进全局 ETA**：`eta ±= timeStep*60`；追加等时线；`calculateShapeIso()`。
12. **到达测试**（见 6.8）。
13. **停止条件**：到达、`nbIso > 3000`、无存活点、候选为空、`aborted`。

### 5.4 未到达时的回退

循环结束仍未到达时：

- 把 `eta` 重置为初始 `realEta`。
- 在最后一条等时线上选择距终点最近的点。
- `drawResult` 绘制到该点的路径；弹出提示（"未到达"）。
- 反向路由则标记 `i_done` 并调用 `showIsoRoute()`。

---

## 6. 核心子算法

### 6.1 风/流采样与插值

#### 6.1.1 数据入口

`DataManager::getInterpolatedWind`（`src/DataManager.cpp:311-339`）：

```
getInterpolatedWind(lon, lat, t, &u, &v, mode, debug)
  -> getInterpolatedValue_2D(DATA_WIND_VX, DATA_WIND_VY,
                             DATA_LV_ABOV_GND, 10, ..., UV=true)

getInterpolatedCurrent(...)
  -> getInterpolatedValue_2D(DATA_CURRENT_VX, DATA_CURRENT_VY,
                             DATA_LV_MSL, 0, ..., UV=true)
```

- **路由只用 10 m 风与 MSL 流**；其他高度层仅用于显示。
- 主 GRIB 先查；若缺少该键，再查单独的流 GRIB（`DataManager.cpp:235-266`）。
- 正常返回：`u` = 速度（节），`v` = 来向（弧度，0..2π）。`interpolation.cpp:92-99` 用 `complex(-V,-U)` 转成来向。
- 强制风/流路径（`forceWind`、`forcedTWS/TWD`）直接把 UI 的度写进弧度槽，下游 `radToDeg` 会误读；这是历史 bug，不建议复刻。

#### 6.1.2 时间括号

`Grib::find_recordsAroundDate`（`src/Grib.cpp:363-383`）：

```python
def find_brackets(series, t):
    # series: sorted dict time -> record
    keys = sorted(series)
    after = first key >= t
    if after is None:
        before = last key (< t) if any
        after = None
    elif after == t:
        before = after
    else:
        before = previous key if any
    return before, after
```

由此产生的行为（`Grib.cpp:385-435`、`456-474`）：

| 情况 | 2D（风/流等矢量） | 1D（标量） |
|---|---|---|
| `t` 正好命中记录 | 正常（同一记录） | **失败**（`tPrev==tNxt`，除零） |
| 首记录之前 | 失败 | 失败 |
| 末记录之后 | **常量外推**（返回末记录值） | **失败** |
| 两条记录之间 | 线性插值 | 线性插值 |

时间权重：

```
ratio = (t - t_prev) / (t_next - t_prev)
value = v_prev + (v_next - v_prev) * ratio
```

2D 的时间混合在每种矢量插值模式内部完成；1D 的时间混合在 `Grib::interpolateValue_1D`。

#### 6.1.3 空间插值（标量/单分量）

`GribRecord::getInterpolatedValue`（`src/GribRecord.cpp:217-355`）：

1. 若点在网格外，尝试 `px+360`、`px-720`（跨日期变更线）；仍失败返回 `GRIB_NOTDEF`。
2. 计算单元索引与小数偏移：
   ```
   i0 = floor((px - Lo1) / Di); j0 = floor((py - La1) / Dj)
   dx = (px - Lo1)/Di - i0; dy = (py - La1)/Dj - j0
   i1 = 0 if (isFull and px >= Lo2) else i0+1
   sigDj = 0 if dy == 0 else 1
   x00=(i0,j0) x01=(i0,j0+sigDj) x10=(i1,j0) x11=(i1,j0+sigDj)
   ```
3. 有效角点数 `nbval`：
   - `nbval < 3` → `GRIB_NOTDEF`
   - `nbval == 4` → 伪 Hermite 双线性：
     ```
     dx = (3 - 2*dx) * dx * dx
     dy = (3 - 2*dy) * dy * dy
     x1 = (1-dx)*x00 + dx*x10
     x2 = (1-dx)*x01 + dx*x11
     val = (1-dy)*x1 + dy*x2
     ```
   - `nbval == 3` → 三角形插值：
     ```
     k = kx + ky
     if k < 0 or k > 1: val = NOTDEF
     elif k == 0: val = xa
     else:
         vx = k*xb + (1-k)*xa
         vy = k*xc + (1-k)*xa
         k2 = kx / k
         val = k2*vx + (1-k2)*vy
     ```
   - 另有一条最近邻分支，但路由始终用 `MUST_INTERPOLATE_VALUE`，不走该分支。

`GribRecord::getValue_TWSA`（`GribRecord.cpp:126-211`）返回四个角的原始值，要求四角全部有效；四个槽位始终按 **SW, NW, SE, NE** 排列（`u0..u3` / `v0..v3`）。

#### 6.1.4 矢量插值三模式

`src/interpolation.cpp`，枚举 `dataDef.h:150-155`：

- `INTERPOLATION_UKN = 0`：使用 `DataManager::interpolationMode`（默认 HYBRID）。
- `INTERPOLATION_TWSA = 1`：True Wind Speed/Angle，速度与角度分别插值。
- `INTERPOLATION_SELECTIVE_TWSA = 2`：TWSA + 旋转方向选择，避免 0/360° 翻转。
- `INTERPOLATION_HYBRID = 3`：默认；在投影网格空间插值 U/V，并单独插值模长。

**TWSA（1）**

```python
# 网格归一化（注意：假设网格原点为 lon=0, lat=-90）
d_long = lon if lon >= 0 else lon + 360
d_lat = lat + 90
frac_lon = (d_long / lon_step) % 1
frac_lat = (d_lat / lat_step) % 1

# 速度：双线性
u01 = u0 + (u1 - u0) * frac_lat
u23 = u2 + (u3 - u2) * frac_lat
speed = u01 + (u23 - u01) * frac_lon

# 角度：沿纬线折叠 Δ，再沿经线插值
a01 = wrap_pi(v1 - v0)
v01 = A360_rad(v0 + a01 * frac_lat)
a23 = wrap_pi(v3 - v2)
v23 = A360_rad(v2 + a23 * frac_lat)
a = wrap_pi(v23 - v01)
angle = A360_rad(v01 + a * frac_lon)
```

时间：速度线性；角度按折叠差线性，再归一化。

**选择性 TWSA（2）**

- 速度同 TWSA。
- 每条纬线边记录角度变化方向 `rot_step`。
- 若两条边的旋转方向一致，经度方向按普通角度插值；否则把两个端点转为复矢量 `u*cos(v), u*sin(v)` 做复数线性插值，再取模/幅角，并标记旋转方向未知。
- 时间维同理：旋转方向一致或任一未知时，按速度+折叠角线性；否则对两个时间结果做复数插值。

**HYBRID（3，默认）**

使用记录真实的网格原点 `latMin/lonMin`（而不是假设 0/−90）：

```python
i0 = floor((lon - grid_lon) / lon_step)
j0 = floor((lat - grid_lat) / lat_step)
if frac != 0 and lat_step < 0:
    j0 += 1

d_long = grid_lon + i0 * lon_step
d_lat = grid_lat + j0 * lat_step
ratio_lon = (lon - d_long) / lon_step
ratio_lat = (lat - d_lat) / lat_step
if ratio_lon < 0:
    ratio_lon = 1 + ratio_lon
if ratio_lat < 0:
    ratio_lat = 1 + ratio_lat

# 每个角点的模长
ro_i = hypot(u_i, v_i)

# U、V、模长分别双线性
u = bilerp(u0, u1, u2, u3, ratio_lat, ratio_lon)
v = bilerp(v0, v1, v2, v3, ratio_lat, ratio_lon)
ro = bilerp(ro0, ro1, ro2, ro3, ratio_lat, ratio_lon)

# 方向来自插值后的 U/V，大小来自单独插值的 ro
angle = A360_rad(arg(complex(-v, -u)))
speed = ro
```

时间维：分别对 `u`、`v`、`ro` 线性插值，再按上式取方向和模长。

原实现中非 UV 路径在 `interpolation.cpp:717` 有一个角点用错的 bug（`SA_2_UV(u0,v1,ro0)`），但路由始终 `UV=true`，不受影响。

#### 6.1.5 单位与合成

- 加载时 `GribRecord::unitConversion`（`GribRecord.cpp:65-83`）：
  - 风速/流速：m/s × `1.9438445` → 节。
  - 降水率：×3600 → mm/h；累计降水：÷周期 → mm/h。
  - 气压保持 Pa，温度保持 K；显示层再换算。
- 缺失值：`GRIB_NOTDEF = -999999999`，通过 bitmap 判断。
- 路由的风/流方向在 `DataManager` 出口是**来向弧度**；`routage.cpp` 立刻 `radToDeg` 转为度。
- 合成风：父点预扫描中
  ```
  (wind_speed, wind_angle) = calculateSumVect(wind_angle, wind_speed,
                                               current_angle, current_speed)
  ```
  仅当 `current_speed > 0` 时执行；否则保留纯风。

#### 6.1.6 whatIf 与反向

- **whatIf**：`whatIfUsed=true` 时，风场时间平移 `whatIfTime` 小时、风速乘以 `whatIfWind/100`；仅对 `workEta`/`whatIfJour` 满足条件的时间段生效。
- **反向**：`i_iso=true` 时，风/流方向加 180°（因为船在时间上倒推），ETA 递减。
- 强制风/流：直接使用 `forcedTWS/TWD`、`forcedCS/CD`，不查 GRIB；注意其角度单位 bug。

### 6.2 极曲线

#### 6.2.1 文件与内存布局

`Polar::setPolarName`（`src/Polar.cpp:79-339`）：

- 文件在 `appFolder["polar"]` 下，扩展名 `.csv`（分隔符 `;`）或 `.pol`（分隔符 `\t`）。
- 首行首格必须是 `TWA\TWS`、`TWA/TWS` 或 `TWA`；其余为 TWS 列，必须严格递增。
- 若首个 TWS ≠ 0，插入 0 节列；若首行 TWA ≠ 0，插入 0° 行；缺失单元补 0。
- 单元格乘以 `coeffPolar`：仅当当前选中的船是 `BOAT_REAL` 时取 `polarEfficiency/100`，否则 1.0。**注意它绑定的是"当前选中的船"，不一定是执行路由的船。**
- 布局：`polar_data[tws_count * i_twa + i_tws]`（TWA 主序）。

预计算（`Polar.cpp:217-286`）：

- TWS 从 0 到 60，步长 0.1；TWA 从 0 到 180，先 1° 粗扫，再在最优点 ±1° 内以 0.1° 细扫。
- `bvmg = speed * cos(TWA)`；记录 `best_vmg_up`（最大正值）与 `best_vmg_down`（最负值），以及最大船速 `maxSpeed`。

#### 6.2.2 `myGetSpeed` 双线性查表

`src/Polar.cpp:411-477`：

```python
def my_get_speed(tws, twa):
    twa = abs(twa)
    tws = clamp(tws, tws_table[0], tws_table[-1])
    twa = clamp(twa, twa_table[0], twa_table[-1])

    i2 = first index with twa_table[i] >= twa
    i1 = i2 if twa_table[i2] == twa else i2 - 1
    k2 = first index with tws_table[k] >= tws
    k1 = k2 if tws_table[k2] == tws else k2 - 1

    a = polar[i1, k1]; b = polar[i2, k1]
    c = polar[i1, k2]; d = polar[i2, k2]

    inf = a if i1 == i2 else a + (twa - twa_table[i1])*(b-a)/(twa_table[i2]-twa_table[i1])
    sup = c if i1 == i2 else c + (twa - twa_table[i1])*(d-c)/(twa_table[i2]-twa_table[i1])

    if sup == inf:
        return inf
    if k1 == k2:
        return (inf + sup) / 2.0      # 原实现特殊处理
    return inf + (tws - tws_table[k1])*(sup-inf)/(tws_table[k2]-tws_table[k1])
```

- TWA 取绝对值，极曲线左右对称。
- 查表索引从 `mid_twa` / `mid_tws` 开始二分，性能优化，不影响结果。
- 夹取后不会返回 0（除表值为 0）。

`getSpeed`（`Polar.cpp:396-409`）：

```python
def get_speed(tws, twa, engine=True):
    if tws < 0:
        return 0
    bs = my_get_speed(tws, twa)
    if engine and selected_boat and bs < selected_boat.minSpeedForEngine:
        return selected_boat.speedWithEngine
    return bs
```

- 默认 `minSpeedForEngine=0`、`speedWithEngine=4 kn`（`boat.cpp:46-47`、`boatReal.cpp:86-87`）。
- 引擎回退使用**当前选中的船**的参数，不是极曲线所属船。

#### 6.2.3 BVMG 限角

- `getBvmgUp(TWS)` / `getBvmgDown(TWS)`（`Polar.cpp:352-394`）返回最佳 VMG 对应的 TWA（度），用于限制上/下风极限。
- 查表索引 `round(TWS*10)`；`getBvmgUp` 在 `val == 0` 时返回最后一个值；`getBvmgDown` 的 `val < 0` 分支返回 `best_vmg_up`，实际不可达。Python 应显式夹取索引。
- 引擎开启且 `minSpeedForEngine > 0` 且该角度速度低于阈值时，上风限角退化为 0°、下风限角退化为 180°。

#### 6.2.4 等时线模式下的速度计算

`findPointThreaded`（`routage.cpp:93-109`）：

```python
twa = wrap180(cap - wind_angle)  # 度
limit = polar.get_bvmg_up(wind_speed)

if abs(twa) < limit and twa != 90:
    bs = polar.get_speed(wind_speed, limit)
    bs *= abs(cos(radians(limit)) / cos(radians(abs(twa))))
else:
    limit = polar.get_bvmg_down(wind_speed)
    if abs(twa) > limit and twa != 90:
        bs = polar.get_speed(wind_speed, limit)
        bs *= abs(cos(radians(limit)) / cos(radians(abs(twa))))
    else:
        bs = polar.get_speed(wind_speed, twa)
```

- 若航向比最佳上风角更"顶风"，改用最佳上风角速度，再按 `cos` 比例缩放；下风同理。
- **航向 `cap` 不变**（快速模型不做换舷转向），只是速度被缩放。route module 则会把航向改到最近的可航行舷角（见 6.6）。
- `twa != 90` 的显式判断是源码行为，重实现应保留或说明。
- 若 `current_speed > 0`，再用 `calculateSumVect` 叠加流，得到 SOG/COG。

### 6.3 候选推进 `findPointThreaded`

`src/routage.cpp:65-367`。**没有单独的 `findPoint`**，该函数就是快速模型。

#### 6.3.1 两个子步

```python
def advance(parent, cap, params, env):
    lon, lat = parent.lon, parent.lat
    eta = parent.eta
    ws, wa = parent.wind_speed, parent.wind_angle
    cs, ca = parent.current_speed, parent.current_angle
    bad = False

    for a in (0, 1):  # 两个 getTimeStep() 子步
        dt = routage.get_time_step()  # 可能因 approaching/24h 边界变化
        twa = wrap180(cap - wa)
        bs = speed_with_bvmg(ws, twa)  # 6.2.4

        if cs > 0:
            sog, cog = calculate_sum_vect(cap, bs, A360(ca + 180), cs)
        else:
            sog, cog = bs, cap

        dist = sog * dt / 60.0  # nm
        lon, lat = dest_point(lat, lon, cog, dist)  # 2.4 的中纬近似
        eta += dt * 60  # 仅用于风场采样

        if a == 0:
            # 在第一步的新位置重新采样，并与父点风/流取平均
            nws, nwa = env.wind(lon, lat, eta)
            if cs > 0:
                ncs, nca = env.current(lon, lat, eta)
                nws, nwa = calculate_sum_vect(nwa, nws, nca, ncs)
                # 流也取平均
            wa = A360((wa + nwa) / 2.0)
            ws = (ws + nws) / 2.0

    # 结果：位置已走 2 个时间步；最终 ETA 在构建等时线时被覆盖为 1 个时间步
    return lon, lat, cog, sog, ws, wa, cs, ca
```

关键点：

- **位置前瞻两步**，但构建新等时线时点的 `eta` 被强制写成 `父eta + 1*timeStep`（`routage.cpp:2198-2201`）。快速模型因此存在"位置超前、时间只记一步"的不一致。
- 启用 route module 时，`findRoute` 会把候选点重新积分到恰好一个时间步，从而修正该偏差。
- 两个子步的 ETA 只是风场采样时间；不要把它当作路径 ETA。
- 第一步后重采样的风/流与父点值取**算术平均**（风向用 `A360` 平均），供第二步使用。

#### 6.3.2 推进后的基础字段

- `distOrigin = 大圆距离(origin, point)`（覆盖快速模型的累加距离）。
- `capOrigin = 大圆方位(origin, point)`。
- `distStart/capStart`、`distArrival/capArrival`：
  - `routageOrtho=true`：大圆距离/方位。
  - 否则：屏幕线距离/角度（`A360(-angle+90)`；到起点时角度再 +180）。
- `distIso`：
  - 父点是起点：屏幕距离(起点, 点)。
  - 否则：`findDistancePreviousIso(point, shapeMiddle)`，即点到上一条等时线中线的**屏幕最短距离**（`routage.cpp:2719-2772`）。

#### 6.3.3 快速模型内的过滤

`findPointThreaded` 内部直接丢弃：

- `bad`（风场失败/超时）。
- `|lat| >= 89.9`。
- `visibleOnly && !isInBounderies_strict`。
- 三角形方向错误（见 6.5）。
- 候选点落入 `shapeIso`。
- 冰门（编译关闭）。

海岸/障碍/风速/浪高由调用方在返回后检查。

### 6.4 航向扇 `calculateCaps` 与收敛

#### 6.4.1 扇区生成

`src/routage.cpp:3951-3961`：

```python
def calculate_caps(point, step, full_range):
    caps = []
    cc = 0.0
    while True:
        if cc > full_range / 2:
            cc = full_range / 2
        caps.append(A360(point.capArrival - cc))
        if cc != 0:
            caps.insert(0, A360(point.capArrival + cc))
        if cc >= full_range / 2:
            break
        cc += step
    return caps
```

- 中心是 `capArrival`（到终点的方位），**不是**上一航向。
- 输出顺序：从 `capArrival + half` 递减到 `capArrival - half`（罗盘角递减；`capArrival=0` 时从东侧扫到西侧）。
- 点数约为 `2*floor(half/step)+1`。
- `explo` 不参与扇区生成，只参与抽稀目标。
- 碰撞后重启用 `calculateCaps(parent, 1, 179)`，即 359 个航向（`routage.cpp:1654`）。

#### 6.4.2 收敛（`useConverge`）

仅当 `useConverge && arrivalIsClosest` 时（`routage.cpp:1441-1475`）：

```python
if direct_line_parent_to_arrival_blocked:
    full_range = angleRange
    step = max(3.0, angleStep)
else:
    full_range = max(angleRange / 2, min(angleRange, angleRange / (1 + log(2 * distArrival / minDist))))
    step = max(angleStep / 2, full_range / (angleRange / angleStep))
    step = max(3.0, step)
```

- `distArrival` 是当前父点到终点的距离，`minDist` 是所有存活点到终点的最小距离。
- 当父点接近最优等时线（比值→1）时，`range` 收窄到约 `0.59*angleRange`；比值大时恢复到 `angleRange`。
- 第一步等时线始终用完整扇区。
- 收敛只影响 `workAngleRange`，不改变 `angleRange` 成员本身（抽稀仍用原始 `angleRange`）。

### 6.5 候选过滤与剪枝

#### 6.5.1 基础拒绝

- `|lat| >= 89.9`。
- 投影失败或 `visibleOnly` 且点不在严格投影边界内。
- 反向时同样适用。

#### 6.5.2 三角形方向剪枝

`routage.cpp:194-216`：

```python
if not origin.isBroken:
    if xM1 < 1e4 and Triangle(origin, point, M1).orientation() == right_turn:
        drop(point)
    if xP1 < 1e4 and Triangle(origin, point, P1).orientation() == left_turn:
        drop(point)
```

- `M1`（源码命名）是父等时线索引 n−1 的邻点，`P1` 是索引 n+1 的邻点。
- 邻点坐标只在候选与终点射线夹角 <60° 时设置（`routage.cpp:1557-1576`）；否则 `xP1/yP1/xM1/yM1 = 1e5`（哨兵，表示不可用）。
- `Triangle::signed_area = x1(y2-y3) + x2(y3-y1) + x3(y1-y2)`；>0 左转（+1），<0 右转（−1），=0 共线（`src/Triangle.cpp:14-19`）。
- 屏幕 y 向下，因此"左/右"与地理直觉相反；重实现必须使用同一坐标约定，或统一翻转符号。

#### 6.5.3 航向扇邻线相交（cap limits）

`routage.cpp:1512-1540`：

- `limitRight`（源码命名）：以父等时线 n−2 的点为起点，角度 `A360(90 - capOrigin[n-2])`，长度 `distIso[n-2]` 的屏幕线段。
- `limitLeft`（源码命名）：来自 n+2 的对称线段。
- 候选线：从父点出发，角度 `A360(90 - cap)`，长度父点 `distIso`。
- 若 `parent.distIso < distIso[n-1]` 且候选线与 `limitRight` 有界相交 → 跳过；左侧同理。
- 这是一个启发式，用于阻止候选跨越相邻父点的射线。

#### 6.5.4 形状包含

`routage.cpp:253-265`：

- 若父点不是起点，且候选屏幕坐标落入 `shapeIso`（`OddEvenFill`）→ 丢弃。
- 这去除"落入上一等时线已覆盖区域"的候选，等价于不允许路径回退到已被更早到达的位置。

#### 6.5.5 海岸线与障碍

调用方在候选返回后检查（`routage.cpp:1617-1679`）：

```python
screen_line = QLineF(parent.x, parent.y, point.x, point.y)
world_line = QLineF(parent.lon, parent.lat, point.lon, point.lat)

if checkCoast and map and map.crossing(screen_line, world_line):
    reject(point)
if checkLine and routage.cross_barriere(screen_line):
    reject(point)
```

- `GshhsReader::crossing` 委托 `GshhsPolyReader`：只用世界坐标选网格单元，实际相交测试在**屏幕坐标**的缓存线段上；只覆盖已渲染/可见的 GSHHS 单元（`src/GshhsPolyReader.h:126-201`）。
- 障碍：`ROUTAGE::crossBarriere` → `boat::cross` → `BarrierSet::cross` → `Barrier::cross`，对每条屏障边及闭合边做有界 `QLineF` 相交（`src/Barrier.cpp:316-328`）。
- Python 重实现应使用真实海岸线数据做线段相交（如 `shapely`），不要复刻"仅可见网格"的限制，除非要求逐像素一致。

#### 6.5.6 风速与浪高限制

`routage.cpp:1626-1641`：

```python
twa = abs(point.capOrigin - point.wind_angle)  # 归一化后取绝对值
if twa <= 90 and (point.wind_speed > maxPres or point.wind_speed < minPres):
    reject(point)
if twa >= 90 and (point.wind_speed > maxPortant or point.wind_speed < minPortant):
    reject(point)

if maxWaveHeight < 100:
    wave = dataManager.get_interpolated_value_1D(wave_type, level, lon, lat, eta)
    if wave > maxWaveHeight:
        reject(point)
```

- `twa <= 90` 为上风（顶风）半区，`twa >= 90` 为下风半区；正好 90° 时两边都检查。
- 浪高类型优先 `DATA_WAVES_SIG_HGT_COMB`，否则 `DATA_WAVES_MAX_HGT`；无浪高数据时跳过。
- `maxWaveHeight >= 100` 完全关闭。

#### 6.5.7 "洞模式"全扇区重启

`routage.cpp:1646-1707`：

- 若某个父点的任意候选被海岸/障碍/限制拒绝，且尚未处于洞模式：
  - 丢弃该父点此前生成的所有候选。
  - 用 `calculateCaps(parent, 1°, 179°)` 重新生成 359 个候选。
  - 设置 `hasTouchCoast = true`、父点 `notSimplificable = true`。
- 这样在狭窄水道/岸边可以更密集地搜索，代价是候选数暴增。
- 后续抽稀上限会因 `hasTouchCoast` 放大 1.5 倍。

### 6.6 Route module（精确修正）

#### 6.6.1 `calculateTimeRoute`

`src/routage.cpp:676-826`：

```python
def calculate_time_route(from_pt, to_pt, data, last_lon, last_lat, limit=-1):
    lon, lat = from_pt.lon, from_pt.lat
    eta = data.eta
    eta_limit = eta * 2 if limit == -1 else eta + limit * 2

    orth = Orthodromie(from_pt, to_pt)
    remaining = orth.distance
    ignore_tack_loss = from_pt.isStart
    last_twa = from_pt.wind_angle
    has_eta = True

    while has_eta:
        work_eta = eta
        if data.what_if and data.what_if_jour <= data.eta:
            work_eta += data.what_if_time * 3600

        ok, ws, wa = wind(lon, lat, work_eta, interpolation_mode)
        if not ok:
            has_eta = False
            break

        if current_available:
            cs, ca = current(lon, lat, work_eta)
            ws, wa = calculate_sum_vect(wa, ws, ca, cs)
        else:
            cs = -1

        if data.i_iso:
            wa = A360(wa + 180)
        if data.what_if and data.what_if_jour <= data.eta:
            ws *= data.what_if_wind / 100.0

        cap = orth.bearing  # 每一步重新指向目标
        twa = wrap180(cap - wa)

        bvmg_up = polar.get_bvmg_up(ws)
        bvmg_down = polar.get_bvmg_down(ws)

        if abs(twa) < bvmg_up:
            twa = bvmg_up
            cap1 = A360(wa + twa)
            cap2 = A360(wa - twa)
            cap = cap1 if my_diff_angle(cap, cap1) < my_diff_angle(cap, cap2) else cap2
        elif abs(twa) > bvmg_down:
            twa = bvmg_down
            cap1 = A360(wa + twa)
            cap2 = A360(wa - twa)
            cap = cap1 if my_diff_angle(cap, cap1) < my_diff_angle(cap, cap2) else cap2

        bs = polar.get_speed(ws, twa)

        if cs > 0:
            bs, cap = calculate_sum_vect(cap, bs, A360(ca + 180), cs)

        if (
            not ignore_tack_loss
            and data.speed_loss_on_tack != 1.0
            and ((twa > 0 and last_twa < 0) or (twa < 0 and last_twa > 0))
        ):
            bs *= data.speed_loss_on_tack
        else:
            ignore_tack_loss = False

        last_twa = twa
        dist = bs * data.vac_len / 3600.0
        prev_remaining = orth.distance

        lon, lat = dest_point(lat, lon, cap, dist)
        orth.set_start_point(lon, lat)
        remaining = orth.distance

        if remaining < dist or prev_remaining < dist:
            eta += data.vac_len
            break
        eta += data.vac_len

    if not has_eta:
        return 1e6

    last_lon, last_lat = lon, lat
    return abs(eta - data.eta)
```

要点：

- **每一步重新指向目标**（`orth.bearing`），不是固定初始航向。
- 上/下风限角会把 `twa` 改为最佳角，并选择较近的一舷；与快速模型不同，这里**改变航向**。
- 换舷损失只在 `twa` 符号翻转时应用一次，起点不计。
- 流按 `A360(ca+180)` 叠加。
- 返回的是"从父点 ETA 到到达目标所用秒数"的绝对值；到达目标即停止。
- `limit` 只影响风场可用的时间上限判断（源码写法特殊），不是硬停止条件；真正的停止是到达目标或风场失败。

#### 6.6.2 `findRoute`

`src/routage.cpp:542-652`：

```python
def find_route(point_list):
    for point in point_list:
        from_pt = point.origin
        to_pt = point
        data.eta = point_list[0].origin.eta
        data.time_step = routage.get_time_step()

        real_time = calculate_time_route(from_pt, to_pt, data, last_lon, last_lat)
        if real_time > 1e5:
            point.isDead = True
            continue

        if real_time != data.time_step * 60:
            # 按比例缩放距离后重试
            distance = point.distOrigin * data.time_step * 60 / real_time
            to_pt = dest_point(from_pt.lat, from_pt.lon, from_pt.capOrigin, distance)
            real_time = calculate_time_route(from_pt, to_pt, data, last_lon, last_lat)

        if real_time != data.time_step * 60:
            # 牛顿法求沿航向的距离，使耗时恰好等于一个时间步
            x = distance
            for n in range(2, 22):
                y = route_function(x) - data.time_step * 60
                if y > 1e5:
                    break
                if round(y) == 0:
                    to_pt = dest_point(from_pt.lat, from_pt.lon, from_pt.capOrigin, x)
                    point.foundByNewtonRaphson = True
                    break
                deriv = route_function_deriv(x)
                if deriv == 0:
                    break
                x = abs(x - y / deriv)

        # 命中后写回
        point.lon, point.lat = last_lon, last_lat
        point.distOrigin = great_circle(from_pt, point).distance
        point.capOrigin = great_circle(from_pt, point).bearing
```

- `routeFunction(x)`：从父点沿 `from_pt.capOrigin` 走 `x` 海里，调用 `calculateTimeRoute` 到该目标，返回与时间步的秒差。
- `routeFunctionDeriv(x)`：数值导数；`minGap = x/100`，最多 199 次采样；若左右函数值相等则增大 `minGap`；中心差分 `(yr-yl)/(xr-xl)`。
- 牛顿迭代上限约 20 次；`round(y)==0` 即误差小于 1 秒。
- 失败点标记 `isDead`。
- `data.eta` 取该批第一个点的父点 ETA；`data.time_step` 是本轮 `getTimeStep()`。

**route module 的插值 bug**（`routage.cpp:716`）：

```cpp
getInterpolatedWind(..., INTERPOLATION_DEFAULT && workEta<=maxDate && (...))
```

`INTERPOLATION_DEFAULT` 是一个整数常量（默认 3），与布尔表达式做 `&&` 后变成 `1`（TWSA）或 `0`（UKN→使用配置默认）。因此 route module 在条件为真时实际用 TWSA，而不是 HYBRID。Python 重实现建议直接使用配置的插值模式，并在文档中注明与 C++ 的差异。

### 6.7 清理管线

清理顺序（`routage.cpp:1767-2126`）：

```
removeCrossedSegments
→ checkIsoCrossingPreviousSegments
→ pruneWake
→ epuration(50% 超额)
→ smoothing
→ 终检循环（最多 10 次：交叉检查 + route module + 排序）
→ epuration(剩余超额)
```

#### 6.7.1 `removeCrossedSegments`

`routage.cpp:3582-3752`：

- 对相邻点 `p[n]`、`p[n+1]`，分别从终点（或反向的起点）连线得到 `l1`、`l2`。
- 判断 `differentDirection`：
  - `(angle > 60° or abs(|l1|-|l2|) > maxDist)` 且 `origin` 不同 且 两段父→子线段不相交；或
  - 前一点的 `origin.isBroken`、`origin` 不同 且 两段父子线段不相交。
- 准则值：`differentDirection` 时为 0；否则取"父点中点→p[n]"与"父点中点→p[n+1]"的夹角（归一到 `[0,360)`）。
- 按准则值从大到小处理；只移除准则值 ≥180 的点对；每次移除 `distIso` 较小的点，并重算邻居准则。
- 作用：消除等时线上的折叠/自交。

#### 6.7.2 `checkIsoCrossingPreviousSegments`

`routage.cpp:3280-3345`：

- 丢弃落入 `shapeIso` 的点。
- 若点的 `origin.isBroken`，把 `origin→point` 段在父端缩短 1%（`pointAt(0.01)`），逐段测试与 `shapeIso` 的相交；并把 `point→next` 与 `shapeMiddle` 测试。
- 有界相交则移除；设置 `somethingHasChanged`。

#### 6.7.3 `pruneWake`

`routage.cpp:2832-2913`：

- 仅在 `arrivalIsClosest` 时启用；`wakeAngle < 1` 直接返回。
- 对候选 `p`（`origin` 未 broken）：
  - `l2 = 终点→p`。
  - 遍历最后一条等时线上的点 `m`：`l1 = 终点→m`；跳过 `|l1| >= |l2|`、`m.isDead`、`|l1|/|l2| < 0.3`。
  - 楔形：顶点 `m`；`wakeDir = l1.angle()`；射线 1 长度 `2*|l2|`、角度 `wakeDir + wakeAngle/2`；射线 2 角度 `wakeDir - wakeAngle`（源码如此，非对称）；闭合回 `m`。
  - 若 `p` 在楔形内：若开启海岸/障碍检查，仅当 `checkCoastCollision2(p,m)` 为 false（即直线无阻挡）时移除；否则直接移除。
- 作用：剪掉被更早等时线"尾流"遮挡、明显不可能更优的点。

#### 6.7.4 `epuration`

`routage.cpp:3421-3580`：

```python
def epuration(self, to_be_removed):
    if size <= 1 or size <= to_be_removed:
        return

    # 分离线：shapeIso 包围盒中心 → 终点（若终点在盒内则 → 起点）
    sep = line_from(box_center, arrival)
    sep = extend(sep, 10)
    sep = extend(sep, 10)

    right_side, left_side = [], []
    state = "right"
    for p in points:
        if state == "right" and Triangle(sep.p2, sep.p1, p).orientation() == left_turn:
            right_side.append(p)
        else:
            state = "left"
            left_side.append(p)

    # 按两侧长度平衡移除数量
    if not right_side:
        remove_right, remove_left = 0, to_be_removed
    elif not left_side:
        remove_right, remove_left = to_be_removed, 0
    elif len(right_side) == len(left_side):
        remove_right = remove_left = to_be_removed // 2
    else:
        balance = min(len(right_side), len(left_side))
        if len(right_side) > len(left_side):
            remove_right = balance + (to_be_removed - balance) // 2
            remove_left = to_be_removed - remove_right
        else:
            remove_left = balance + (to_be_removed - balance) // 2
            remove_right = to_be_removed - remove_left

    final_epuration(right_side, count_right)
    final_epuration(left_side, count_left)
    return right_side + left_side
```

- 目标点数：`limit = int(angleRange/angleStep) + explo`；`hasTouchCoast` 时 `limit = int(limit*1.5)`。
- 第一次调用移除超额的 50%，终检后再移除剩余。
- 分离线用屏幕坐标；左右分侧后分别抽稀，保持两侧点数平衡。

`finalEpuration`（`src/routage.cpp:394-541`）：

- 若第一个点的 `origin.isStart`，直接返回（起点等时线受保护）。
- 对每对相邻点计算准则：
  - `origin` 不同且任一 `origin.isBroken` → 179（优先删除）。
  - 与终点射线夹角 >60° 或长度差 >`maxDist` → 179。
  - 否则：取父点中点 `middle`（父点不同）或共同父点；取两点中点 `middleBis`；从 `middleBis` 指向 `middle` 的线按 `initialDist` 设定屏幕长度。准则 = `middle` 到 `p[n]` 与 `middle` 到 `p[n+1]` 两条射线的夹角，若 >180 则取 `360-角度`。
- 每次取**最小**准则的点对，移除"坏点"：
  - 若一个 `origin.isBroken` 另一个不是，保留 broken 的（删除非 broken）。
  - 否则删除 `distIso` 较小的点。
- 移除后重算前后准则，重复直到达到目标。

#### 6.7.5 平滑

`routage.cpp:1830-1873`：

- 非起点等时线，正常 2 遍，反向 10 遍。
- 对 `jj = 1..size-2`，跳过受保护点。
- 若 `distIso[jj]` 是严格局部极小，且两边段长都 ≤ `5*distIso[jj]`，且两边夹角 ≤120°，删除该点，并回退索引重检。

#### 6.7.6 终检与构建新等时线

- 终检循环最多 10 次：重查交点；若 `useRouteModule` 且未完成则 `findRoute`；丢弃 dead/重复/出界/穿岸；同父点按三角形方向排序；再次 `removeCrossedSegments` / `checkIsoCrossingPreviousSegments`。
- 构建新等时线（`routage.cpp:2138-2268`）：
  - 丢弃 dead。
  - 若 `origin` 不是起点，计算平均间距 `averageGap = 10*sum/N`。
  - 对每个点 `n`，若段 `n→n+1` 穿海岸/障碍，或段长 > `averageGap`，或 `|ΔcapArrival|>30°`、`|ΔcapStart|>30°`、`|ΔcapOrigin|>150°`，标记 `isBroken`。
  - 点 `eta = eta ± timeStep*60`，`isoIndex=n`。
  - 追加到 `origin.myChildren` 和新等时线。
- 同一父点的子点最终按三角形方向排序（`routage.cpp:2061-2079`）。

### 6.8 到达判定与结果回溯

#### 6.8.1 到达测试

`routage.cpp:2397-2418`：

```python
to = VlmPoint(arrival.lon, arrival.lat)
for point in new_iso:
    d = great_circle(point, to).distance
    if d < polar.maxSpeed * 1.1 * (time_step / 60.0):
        if (checkCoast and map.crossing(point→arrival)) or \
           (checkLine and cross_barriere(point→arrival)):
            continue
        this_time = calculate_time_route(point, to, data, None, None,
                                         (time_step + 1) * 60)
        if this_time <= time_step * 60:
            arrived = True
            break
```

- 半径阈值：`maxSpeed * 1.1 * Δt` 海里；`maxSpeed` 是极曲线最大船速。
- 直线必须无海岸/障碍阻挡。
- 再用 route module 验证是否能在**一个时间步内**到达。
- 反向路由：`i_arrived` 时直接跳出。

#### 6.8.2 选择最快到达点

`routage.cpp:2420-2457`：

- 在所有"直线无阻挡"的新等时线点中，选择 `calculateTimeRoute` 时间最小者。
- `realEta = eta + minTime`（`eta` 是本轮等时线时间）。
- `drawResult(best_point)`。
- 若有备选路由，调用 `calculateAlternative()`。

#### 6.8.3 `drawResult`

`routage.cpp:3015-3053`：

```python
def draw_result(point):
    initial_road = old_result.points[1:]
    result.clear()
    if arrived:
        result.append(arrival_point)
    p = point
    while True:
        result.append(p)
        if p.isStart:
            break
        p = p.origin
    result.last().notSimplificable = True
    result.extend(initial_road)
    result.show()
```

- 父链回溯到起点；`isBroken` 处在绘制时断线。
- pivot 路由会把祖先路径 `initialRoad` 拼回去。

#### 6.8.4 `showBestLive`

- 每轮更新 `pivotPoint`：新等时线上 `distArrival` 最小的点（`routage.cpp:2312-2316`）。
- 每 4 条等时线调用 `slot_drawWay`，沿 `pivotPoint.origin` 链绘制当前最优路径（`routage.cpp:3085-3091`）。
- 只影响显示，不影响最终结果。

---

## 7. 衍生模式

### 7.1 反向等时线

`calculateInverse`（`routage.cpp:4139-4157`）与 `showIsoRoute`（`routage.cpp:4158-4526`）：

- 设置 `i_iso = true`；把正向等时线改色、隐藏正向段，强制显示等时线。
- `calculate()` 中交换角色：`arrival = 原起点`，`start = 结果路径上的点`（若已到达取索引 1，否则取第一个）。
- `i_eta = start.eta`；每个时间步 ETA **递减**；风/流方向 +180°；等时线存入 `i_isochrones`。
- 到达测试改为"是否回到原起点"；`i_done` 后调用 `showIsoRoute()`。
- 对话框要求反向路由的时间步固定（`timeStepLess24 == timeStepMore24`）。

`showIsoRoute` 用于计算"最晚出发时间包络"：

- `goal = (timeStepMore24 - isoRouteValue) / timeStepMore24`，从 `goal - 0.2` 开始，每次 +0.2，直到 0.3。
- 对正向结果路径的每一段，与反向等时线求交，选择最近的交点。
- 用 `newtonRaphson` 在归一化距离比 `dist1/(dist1+dist2) - goal` 上求根（200 次迭代，数值导数，步长 `|x0|/1e6`）。
- 生成左右链条，构造填充的浅灰包络，写入 `isoRoutes`。
- 这是**显示/分析**功能，不是主路径算法的一部分；Python 可先不复刻，除非需要最晚出发时间。

### 7.2 备选路由 `calculateAlternative`

`routage.cpp:4824-4941`：

- `optionThreshold = thresholdAlternative / 100`（默认 0.5）。
- `limitNb = round((result.size() - 1) * optionThreshold)`；分叉点 `t = result[limitNb]`。
- 从约 85% 位置的等时线开始搜索：`i = round((isochrones.size()-1) * 0.85)`。
- 对等时线上每个点 `P`：
  - 若 `t` 是 `P` 的祖先，跳过。
  - 用 `calculateTimeRoute(P, to)` 估算到达时间。
  - 按 `P.eta + time` 排序。
  - 构造 `P` 到起点的父链；若链中含已选 limit 点则跳过。
  - 最多保留 `nbAlternative` 条；每条用白色绘制，并更新 limit 点。
- 用途：给出"从主路径某处绕行"的备选方案。

### 7.3 多段路由 `multiRoutage`

- 构造函数/`setFromRoutage` 的多段分支（`routage.cpp:4082-4091`）。
- 在起始时间上按 `multiDays/Hours/Min` 递增，逐段计算；每段是一个 `ROUTAGE`，名称前缀按段号（A–Z）变化。
- `multiNb` 递减；`convertToRoute` 后若还有剩余段，创建下一段 pivot 路由。
- 用于"滚动发船/多天出发"场景。

### 7.4 pivot 路由 `setFromRoutage`

`routage.cpp:4000-4100`：

- 复制父路由的参数、船、颜色等。
- `start = pivotPoint`；`eta = pivotPoint.eta`；`routeFromBoat = false`；`isPivot = true`。
- 预置 `result`：把每个祖先等时线的 `way` 点（除索引 0）和 `pivotPoint` 拼入；最后一个点 `notSimplificable = true`；隐藏父路由的等时线/结果/best-live。
- `editOptions=true` 时设置 `isNewPivot=true` 并弹出编辑对话框；否则直接 `calculate()`。
- 在 `calculate()` 中 pivot 的 `eta` 不额外加 `vacLen`。

### 7.5 转换为 `ROUTE`：`convertToRoute`

`routage.cpp:3108-3272`：

- 沿 `fromRoutage` 向上跳过 pivot 链。
- 询问是否简化/删除路由；创建 `ROUTE`，继承船、开始时间、海岸检测、颜色、`speedLossOnTack`。
- 明确 `setUseVbVmgVlm(false)`：转换后的航点模拟不使用 VLM 的 VBVMG 目标搜索。
- 对 `result` 中每个点（连续重复的坐标去重）：
  - POI 名称：`sprintf("%.5i", size - n)` 加 `poiPrefix`。
  - 坐标：`convertionLon/convertionLat`。
  - 序列：`n*10`。
  - `notSimplificable` 复制。
- 删除 `result`，隐藏 POI；从尾部删除没有 ETA 的 POI；特殊处理起点附近的 `prevVac`。
- 删除该 `ROUTAGE`，或按多段逻辑链到下一段。

---

## 8. Python 重实现建议

### 8.1 模块划分

```
qtvlm_router/
├── params.py        # RoutageParams（全部默认值、设置映射）
├── angles.py        # A360/A180/wrap180/my_diff_angle
├── geo.py           # dest_point、great_circle、loxodrome、矢量合成
├── polar.py         # Polar（解析、双线性、BVMG、engine）
├── wind.py          # WindField 协议、GRIB 读取、时间/空间插值
├── model.py         # VlmPoint、Isochrone（点集 + 父索引）
├── router.py        # 主循环、扇区、推进、过滤
├── prune.py         # 三角形/形状/邻线剪枝
├── cleanup.py       # removeCrossedSegments、epuration、平滑
├── obstacles.py     # 海岸线/障碍线段相交（shapely）
└── export.py        # 路径回溯、ROUTE 导出、GeoJSON
```

### 8.2 数据结构

建议用**结构数组（SoA）+ 整数索引**替代 C++ 的指针树，便于向量化和序列化：

```python
from dataclasses import dataclass, field


@dataclass
class VlmPoint:
    lon: float
    lat: float
    eta: int  # epoch 秒
    origin: int | None = None  # 父点全局索引
    origin_nb: int = 0
    iso_index: int = -1
    is_start: bool = False
    is_dead: bool = False
    is_broken: bool = False
    not_simplificable: bool = False
    wind_speed: float = 0.0
    wind_angle: float = 0.0  # 来向，度
    current_speed: float = -1.0
    current_angle: float = 0.0
    cap_origin: float = 0.0  # COG
    cap_start: float = 0.0
    cap_arrival: float = 0.0
    dist_start: float = 0.0
    dist_arrival: float = 0.0
    dist_origin: float = 0.0
    dist_iso: float = 1e6
    x: float = 0.0
    y: float = 0.0
    speed: float = 1e5
    x_p1: float = 1e5
    y_p1: float = 1e5
    x_m1: float = 1e5
    y_m1: float = 1e5
    found_by_newton: bool = False


@dataclass
class Isochrone:
    points: list[VlmPoint]  # 或全局索引数组
    eta: int
```

- 已完成等时线只读，父索引不会失效。
- 维护全局 `points` 列表和每代的索引区间，便于绘制/回溯。
- `my_children` 不必存储：需要时从 `origin` 反查或构建索引。

### 8.3 向量化候选推进

每个父点的候选数约为 `range/step + 1`（默认 61）。可按父点或整代批量计算：

```python
offsets = np.arange(half, -half - 1e-9, -step)  # 与源码一致：+half → −half
caps = np.mod(parent.cap_arrival + offsets, 360)

twa = wrap180(caps - parent.wind_angle)
bs = np.array([speed_with_bvmg(parent.wind_speed, a) for a in twa])

if parent.current_speed > 0:
    sog, cog = vector_add(caps, bs, a360(parent.current_angle + 180), parent.current_speed)
else:
    sog, cog = bs, caps

dist = sog * dt_min / 60
lon2, lat2 = dest_point_vec(parent.lon, parent.lat, cog, dist)
```

- 极曲线查表用 `np.searchsorted` 找 `i1/i2/k1/k2`，再向量化双线性；注意 `k1 == k2` 的平均分支。
- `dest_point` 的经度归一化用 `np.mod(lon + pi, 2*pi) - pi`。
- 过滤用布尔掩码，最后统一生成 `VlmPoint`。

### 8.4 GRIB 读取

- 推荐 `cfgrib` + `xarray`（或 `pygrib`）读取 GRIB1/2；输出 `u10`、`v10`、海流、浪高。
- 预先重采样到规则经纬网格，统一为 `(time, lat, lon)`；注意 GRIB 的网格原点/步长/方向（`Lo1/La1/Di/Dj`）可能与 qtVlm 的假设不同。
- 若要与 qtVlm 数值对齐，需复刻：
  - m/s → 节（×1.9438445）。
  - 风/流矢量转来向：`angle = atan2(-u, -v)`（按 qtVlm 的 U/V 定义），归一化。
  - 伪 Hermite 空间插值；时间线性；HYBRID 的方向/模长分离。
- 若追求物理正确而非逐位一致，建议用标准的双线性/双三次矢量插值，并在文档中标注与 qtVlm 的差异。
- 本地气象样例数据（NetCDF/CSV/NPZ，非 GRIB）的位置、格式与读取注意事项见 [8.9 气象样例数据](#89-气象样例数据本地)。

### 8.5 并行与确定性

- 快速模型候选生成可按父点并行（qtVlm 用 `QtConcurrent::blockingMapped` 分块），因为每个候选只读父点。
- 清理步骤（`removeCrossedSegments`、`epuration`、平滑）必须串行且保持原顺序，否则结果会变。
- 并行归约时按原索引顺序合并，避免浮点累加顺序变化。
- 建议先实现串行版本，验证结果后再加并行。

### 8.6 陷阱清单

| # | qtVlm 行为 | 影响 / 建议 |
|---|---|---|
| 1 | 1D 标量插值在时间正好等于记录时刻时失败 | Python 显式处理 `t == t_prev`，返回该记录值 |
| 2 | 2D 在末记录之后常量外推；1D 在末记录之后失败 | 定义统一的外推策略并记录 |
| 3 | TWSA 假设网格原点 `(0, -90)` | 用 HYBRID，或按真实 `latMin/lonMin` 修正 |
| 4 | HYBRID 分别插值 U/V 与模长 | 若需逐位一致则复刻；否则用标准矢量插值 |
| 5 | 强制风/流把度写进弧度槽 | 不要复刻；统一单位 |
| 6 | route module 的插值参数是布尔表达式，实际强制 TWSA | 使用配置的插值模式 |
| 7 | `getBvmgDown` 的 `val<0` 分支引用上风表；`getBvmgUp` 的 `val==0` 取末值 | 显式夹取索引 |
| 8 | HYBRID 非 UV 路径有角点 bug | 路由用 UV，可忽略 |
| 9 | 尾流楔形第二射线用 `wakeDir - wakeAngle`（非对称） | 复刻或对称化，需注明 |
| 10 | `getBvmg` 无 TWS 索引夹取 | 夹取 |
| 11 | `polarEfficiency` 绑定"当前选中的船" | 显式传入系数 |
| 12 | engine 回退使用"当前选中的船"的参数 | 显式传入船参数 |
| 13 | 海岸检查是屏幕空间，且只覆盖已渲染网格 | 用真实海岸线几何 |
| 14 | 位移是中纬近似，不是大圆 | 逐位一致需复刻；否则用大圆终点 |
| 15 | `distStart/distArrival` 是直线距离，不是累计路径长度 | 不要当作已航行距离 |
| 16 | `distIso` 是屏幕像素距离 | 分辨率相关；可改用经纬度近似 |
| 17 | 候选点保存的是父点风/流 | 下一轮会重新采样，注意初始化 |
| 18 | `myDiffAngle` 先取绝对值，丢失符号 | 需要符号时用 `mySignedDiffAngle` |
| 19 | `Polar::A360` 只做一次修正 | 用稳健取模 |
| 20 | `maxWaveHeight=100` 关闭浪高检查 | 用 `None`/`inf` 表达关闭 |
| 21 | 快速模型位置走 2 步、ETA 只记 1 步 | 复刻或修正；route module 会补偿 |
| 22 | 首圈时间步减 `vacLen/60` | 影响第一条等时线间距 |
| 23 | 任一候选被拒会触发该父点 1°/179° 全扇区重启 | 候选数暴增，注意性能 |
| 24 | 抽稀目标 `int(angleRange/angleStep)+explo`，触岸 ×1.5 | 保留该公式以对齐点数 |
| 25 | 起点等时线只在 `finalEpuration` 受保护 | 首轮抽稀可能作用于起点 |
| 26 | 等时线不按日期变更线拆线 | 跨 180° 时屏幕折线可能横穿地图 |
| 27 | ETA 全部 UTC | Python 统一用 UTC epoch |
| 28 | 候选的 `eta` 在构建等时线时被覆盖 | 不要用快速模型内部的临时 ETA |

### 8.7 主循环骨架

```python
def compute_route(params, boat, wind_field, start, arrival, obstacle_set):
    # 初始化
    eta = params.start_eta + boat.vac_len
    start_pt = VlmPoint(
        lon=start.lon,
        lat=start.lat,
        eta=eta,
        is_start=True,
        cap_arrival=bearing(start, arrival),
        dist_arrival=great_circle(start, arrival),
    )
    isochrones = [Isochrone([start_pt], eta)]
    eta = start_pt.eta

    for nb_iso in range(params.max_isochrones):  # 默认 3000
        # 1. 父点预扫描：采样风/流
        # 2. 计算 approaching / arrival_is_closest
        # 3. 对每个存活父点生成候选
        # 4. 过滤 + 清理
        # 5. route module 修正
        # 6. 构建新等时线
        # 7. 到达测试
        if arrived:
            return reconstruct(best_point)

        eta += params.time_step(eta)
        if not any_alive:
            break

    return reconstruct(closest_point_on_last_iso)
```

### 8.8 命令行优先（无 UI）

**目标形态**

- 一个纯 Python 包 + 一个 CLI 入口；核心算法库**不导入 Qt/绘图库**，不创建任何窗口。
- CLI 只负责：解析参数 → 加载数据 → 调用路由库 → 序列化结果；路由库也可被其他 Python 程序直接 `import`。
- 推荐入口：`qtvlm-route`（console script）与 `python -m qtvlm_router`。
- 依赖建议：`numpy`；`cfgrib` + `xarray`（GRIB）；`shapely`（海岸线/障碍）；`argparse`（标准库，零额外依赖）或 `click`/`typer`。不要引入 PyQt/PySide。

**为什么 CLI 优先：便于迁移到其他项目**

CLI 优先不是为了做一个终端工具，而是为了把路由能力从 qtVlm 的 GUI/单机形态中解耦出来：

- **边界清晰**：CLI 的输入是文件/参数，输出是文件/JSON；Shell、定时任务、CI、其他语言都可以调用，不依赖 Qt 事件循环或窗口系统。
- **核心可复用**：路由算法放在独立 Python 包中，CLI 只是薄适配层；其他项目可以 `import` 核心库，也可以通过 `subprocess` 调用 CLI。
- **移植成本低**：不复制 `myCentralWidget`、`vlmLine`、`Projection` 视口、`Settings`/`appFolder` 等 GUI/应用层状态，只移植算法所需的纯数据与函数。
- **易于接入**：风场、极曲线、海岸线、障碍、输出格式都通过接口/适配器注入，便于接入其他项目的 GRIB、数据库或地图服务。
- **可验证**：CLI 输出可 diff、可版本化、可做金标准测试；迁移到其他项目后有稳定的行为基线。

**迁移友好的接口设计**

| 设计点 | 要求 | qtVlm 中需要剥离的耦合 |
|---|---|---|
| 核心/CLI 分离 | `core.compute_route(config) -> RouteResult`；CLI 仅解析参数、读写文件 | 路由与 GUI、场景、设置耦合 |
| 无全局状态 | 不使用 `appFolder`、`Settings`、全局 `INTERPOLATION_DEFAULT`；配置显式传入 | 全局数据路径与 `qtVlm.ini` |
| 纯数据类型 | 入参/出参用 dataclass/dict/JSON；不出现 Qt 类型、`QPointF`、`QGraphicsItem` | `vlmPoint`、`QLineF`、图形项 |
| 路径显式 | 所有输入/输出路径由调用方提供；不依赖 cwd 或可执行文件目录 | 资源路径相对可执行文件 |
| 时间显式 | 全部 UTC epoch/ISO-8601；不依赖系统时区/locale | `QDateTime`/本地化显示 |
| 数据源可插拔 | `WindField`、`Polar`、`Coastline`、`BarrierSet` 协议；GRIB 后端可替换 | 硬编码 `DataManager`/GSHHS 读取 |
| 输出可序列化 | JSON schema 版本号；字段稳定；可选 GeoJSON/GPX/CSV | 图形项直接持有状态 |
| 依赖可选 | 核心仅 numpy；`cfgrib`/`shapely` 作为 extras；无 Qt | Qt 全量链接 |
| 可嵌入 | 支持库调用、CLI、子进程三种用法；无 `exec()`/事件循环 | 需要 `QApplication` |
| 可移植 | Linux/macOS/Windows；Python 3.10+；纯 Python 回退 | 平台宏/`QDesktopWidget` 等 |

**典型迁移方式**

1. **作为库**：`from qtvlm_router import compute_route`，传入 dict/dataclass，取回 `RouteResult`。
2. **作为 CLI**：脚本/定时任务调用 `qtvlm-route route --config ...`，读取 JSON。
3. **作为子进程**：其他语言（C++/Java/Go）通过 `subprocess` 调用，JSON 通信。
4. **替换 qtVlm 自身**：保留 qtVlm 的数据读取，改用本 CLI 计算，再把结果转回 POI/ROUTE。

**迁移检查表**

- [ ] `import qtvlm_router` 不触发 Qt/图形导入，不读全局配置。
- [ ] `compute_route(config_dict)` 可在同一进程内连续调用多次，互不污染。
- [ ] 所有路径/时间/参数显式；不依赖 cwd、环境变量、系统时区。
- [ ] 同一输入在 CLI 与库调用下结果一致。
- [ ] 输出 JSON 有 `schema_version`，字段变更遵循兼容策略。
- [ ] 风场/极曲线/海岸/障碍可通过协议替换，不修改核心算法。
- [ ] 无 GUI/事件循环/对话框/`QSettings`/`appFolder` 依赖。
- [ ] 可在 CI/容器/无显示环境运行。

**建议的命令接口**

```bash
# 单次路由
qtvlm-route route \
  --grib wind.grb \
  --current current.grb \
  --polar polar/boat_A35.csv \
  --start 48.0,-5.0 --end 43.0,-9.0 \
  --start-time 2026-11-28T00:00:00Z \
  --out route.json

# 参数较多时用配置文件
qtvlm-route route --config route.toml

# 只检查输入数据
qtvlm-route validate --grib wind.grb
qtvlm-route polar-info --polar boat.csv
```

约定：

- **坐标**：CLI 统一 `LAT,LON`（与 qtVlm 内部的 `QPointF(lon,lat)` 相反，必须显式写清）。同时提供 `--start-lat/--start-lon`、`--end-lat/--end-lon` 以避免歧义。
- **时间**：ISO-8601 UTC（`...Z`），内部转 `time_t` 秒；GRIB 时间范围在启动时校验。
- **输出**：`--out -` 写 stdout；人类可读摘要默认到 stderr，结构化结果写文件。

**输入与输出**

| 类别 | 支持格式 | 说明 |
|---|---|---|
| 风/流/浪 | GRIB1、GRIB2 | 10 m 风、MSL 流、可选有效波高；用 `cfgrib`/`xarray` 读取 |
| 样例 NetCDF | `.nc`（经典或 NetCDF4/HDF5）、`*_long.csv`、`*_cube.npz` | 本地气象样例数据，见 [8.9](#89-气象样例数据本地) |
| 极曲线 | CSV（`;`）或 POL（`\t`） | 兼容 qtVlm 的 `TWA/TWS` 首行与补零规则 |
| 起终点 | `LAT,LON`、GeoJSON、路由 JSON | 终点必须是单点 |
| 障碍 | GeoJSON / Shapefile 线段 | 对应 qtVlm 的 `BarrierSet` |
| 海岸线 | GSHHS 或 GeoJSON 多边形 | 用真实几何做线段相交 |
| 参数 | TOML / YAML / JSON / CLI 覆盖 | 覆盖第 3.1 节全部参数 |

建议的输出 JSON schema：

```json
{
  "schema_version": 1,
  "params": { "angle_range": 179, "angle_step": 3, "...": "..." },
  "start": { "lat": 48.0, "lon": -5.0, "eta": "2026-11-28T00:00:00Z" },
  "arrival": { "lat": 43.0, "lon": -9.0 },
  "final_eta": "2026-12-01T07:30:00Z",
  "route": [
    { "lat": 48.0, "lon": -5.0, "eta": "...", "sog": 6.2, "cog": 210.0,
      "twa": 45.0, "tws": 14.0, "current_speed": 0.8, "current_dir": 120.0 }
  ],
  "isochrones": { "count": 120, "points_per_iso": [1, 3, 5, "..."] },
  "warnings": []
}
```

- 可选输出格式：`--format json|geojson|gpx|csv`。
- 退出码：`0` 成功；`2` 参数/数据错误；`3` 未到达；`4` 无有效路径或 GRIB 覆盖不足。
- 日志：`--verbose` / `--quiet` / `--log-file`；记录参数、数据时间范围、线程数、每代等时线点数。
- 可重复性：算法本身是确定性的；若启用多线程，归并顺序必须固定。无需随机种子。

**无 UI 带来的算法适配**

CLI 没有视口、屏幕坐标和图形项，以下 GUI 相关行为必须显式处理：

| GUI 行为 | CLI 处理 |
|---|---|
| `visibleOnly`（只保留屏幕内点） | 固定为 `false`；CLI 没有视口，否则会错误丢弃大量点 |
| `autoZoom` / `zoomLevel` | 跳过；不依赖 QGraphicsView |
| `showIso` / `showBestLive` / `colorGrib` / 线宽/颜色 | 忽略，只影响绘制 |
| 屏幕像素距离 `distIso`、三角形方向、尾流剪枝 | 使用离屏投影（推荐等距圆柱或墨卡托，固定比例尺）或经纬度平面近似；必须记录所用投影 |
| 海岸线 `GshhsReader::crossing`（仅可见网格、屏幕坐标） | 用真实经纬度几何做线段相交（`shapely` 或向量化自实现） |
| `BarrierSet` 的屏幕线段 | 用 GeoJSON/Shapefile 的经纬度线段 |
| `vlmLine`/`vlmPointGraphic`/`Projection` 视口 | `vlmLine` 退化为 `Isochrone(points)`；实现一个轻量离屏 `Projection` 即可 |
| 进度对话框/消息框 | 改为日志/进度回调；失败通过退出码与 stderr 表达 |
| `routageOrtho` | 建议固定 `true`；用大圆距离/方位，避免屏幕像素距离的分辨率依赖 |

补充：

- 原实现的 `distIso` 是屏幕像素距离。CLI 若要求与 qtVlm 接近，需固定一个离屏投影和缩放级别；否则结果会因比例尺不同而变化。文档输出中应记录该比例尺。
- 原实现的海岸检查只覆盖"已渲染单元格"，CLI 用真实几何会更严格，可能得到更保守（更安全）的路径；这是有意的差异。
- 多线程用 `concurrent.futures`（NumPy 释放 GIL 的工作可用线程池，纯 Python 计算可用进程池）；按父点/候选索引顺序合并，保证确定性。
- 点数上限仍按原实现：最多 3000 条等时线；每条等时线目标 `int(angleRange/angleStep)+explo`（触岸 ×1.5）。

**验收标准（CLI）**

- 一条命令完成：GRIB + polar + 起终点 → 路径文件 + 摘要；无图形环境（headless/CI）可运行。
- 不依赖 Qt/PySide；`--help`、`--version` 可用；错误参数返回非零退出码。
- 输出 JSON 通过 schema 校验；`--format geojson/gpx/csv` 可被常见工具读取。
- 相同输入重复运行结果一致（浮点容差内）；多线程与单线程结果一致。
- 与 qtVlm 对照：同一 GRIB/polar、`visibleOnly=false`、`autoZoom=false`、`routageOrtho=true`、关闭显示选项；比较路径与 ETA，并在输出中记录因海岸几何/插值/投影导致的偏差。
- 单元测试覆盖角度、位移、大圆、极曲线、插值、扇区、清理；CLI 集成测试覆盖退出码与输出 schema。

### 8.9 气象样例数据（本地）

**位置**

```
~/project/routedb_bottomup/data/气象
```

本机绝对路径：`/Users/cap/project/routedb_bottomup/data/气象`。该目录在 qtVlm 仓库之外，不属于 qtVlm 发布内容；示例/测试建议通过环境变量引用，例如 `QTVLM_SAMPLE_DATA=~/project/routedb_bottomup/data/气象`，缺失时自动跳过相关测试。

截至 2026-11-28 检查：538 个文件，约 918 MB。

**目录结构**

| 子目录 | 文件数 / 大小 | 内容 | 主要格式 |
|---|---:|---|---|
| `ec_1p/` | 217 / 106 MB | ECMWF 1° 风场与气压/温度；65 个预报时次 `f0`–`f240`（0–144 h 每 3 h，150–240 h 每 6 h） | `.nc`（经典 NetCDF/COARDS）、`*_long.csv`、`*_cube.npz` |
| `smoc_1p/` | 9 / 73 MB | 表层海流（东向/北向），1°，241 个逐小时时次，1 层深度 | `.nc`（NetCDF4/HDF5）、`*_long.csv`、`*_cube.npz` |
| `海浪/` | 13 / 520 MB | 有效波高、周期、波向；约 0.0833° 网格，81 个时次 | `.nc`（NetCDF4/HDF5）、`*_long.csv`、`*_cube.npz` |
| `海冰/` | 291 / 216 MB | 海冰密集度/厚度/速度、海面高度、海洋温盐等；1°，每文件 1 个时次 | `.nc`（经典 NetCDF）、`*_long.csv`、`*_cube.npz` |
| `台风/` | 6 / 2.2 MB | 台风 `202533W` 历史点、8 组预报集合、路径图/GIF/MP4 | `.json`、`.csv`、`.png/.gif/.mp4` |
| `寒潮/` | 2 / 0.6 MB | 寒潮/恶劣天气预警 1240 条 | `.json`（数组）、`.csv` |

注意：各数据集日期并不重叠（`ec_1p` 为 2025-06-11 起报，`smoc_1p` 为 2025-04-28，`海浪` 为 2026-10-08，`海冰` 为 2025-05）。不要假设它们能拼成同一时刻的完整风/流/浪场；测试时按数据集分别使用。

**字段、单位与时间基准（抽样核对）**

- `ec_1p/*.nc`（经典 NetCDF，`xarray.open_dataset(..., engine="scipy")` 可读）：
  - 维度：`time=1, latitude=181 (-90..90), longitude=360 (-180..179)`，1°。
  - 变量：`PRES_meansealevel`（Pa）、`TMP_2maboveground`（K）、`UGRD_10maboveground`/`VGRD_10maboveground`、`UGRD_100maboveground`/`VGRD_100maboveground`（m/s）。
  - 时间：`seconds since 1970-01-01`（epoch 秒）；每个 `.nc` 一个预报时次。
- `smoc_1p/*.nc`（NetCDF4/HDF5，需 `engine="netcdf4"` 或 `"h5netcdf"`）：
  - 变量：`WATER_EASTWARD_SPEED`（m/s，`surface_sea_water_x_velocity`）、`WATER_NORTHWARD_SPEED`（m/s，`surface_sea_water_y_velocity`）。
  - 维度：`time=241, depth=1, latitude=171, longitude=360`；`depth=0.494 m`（表层，正向下）。
  - 时间：`hours since 1950-01-01 00:00:00`，`calendar=gregorian`。
- `海浪/*.nc`（NetCDF4/HDF5）：
  - 变量：`SEA_WAVE_HEIGHT`（m）、`SEA_WAVE_PERIOD`（s）、`SEA_WAVE_DIRECTION`（degree，`sea_surface_wave_from_direction`，来向）。
  - 维度：`time=81, latitude=681 (-80..90, ~0.0833°), longitude=1440 (-180..179.9167, ~0.0833°)`。
  - 时间：`hours since 1950-01-01`，`calendar=gregorian`。
  - 数据可能以 `scale_factor`/`add_offset` 打包（`_FillValue=-32767`）；用 xarray 读取会自动解码，直接读原始数组时需还原。
- `海冰/*.nc`（经典 NetCDF）：
  - 维度：`time=1, latitude=171 (-80..90, 1°), longitude=360 (-180..179.9167, 1°)`。
  - 变量示例：`usi`（海冰东向速度 m/s）、`vsi`（北向速度 m/s）、`ist`（表面温度 °C）、`zos`（海面高度 m）、`tob`/`sob`（底层温/盐）、`mlotst`（混合层深度 m）等；文件名还含 `siage`、`sithick`、`sisnthick` 等。
  - 时间：`hours since 1950-01-01 00:00:00`；缺失值 `9.96921e+36`。
- `台风/20251201.json`：
  - 顶层 `data` 以风暴编号（如 `202533W`）为键；每个风暴含 `baseInfo`（`beginTime/cName/eName/stormID/year`）、`forecastSets`（8 组，每组 `reportTime/source/forecastPoints`）、`historyPoint`（140 个历史点）。
  - 点字段：`lat/lon/maxsp/minp/power/pressure/radius34/radius50/radius64/direction/speed/strong` 等；预报点含 `forecast_time`，历史点含 `reporttime` 和四象限半径 `r34_ne/...`。
  - 用途：作为"绕开台风/危险区"的场景输入，不是风场数据。
- `寒潮/2026-05-08.json`：JSON 数组，1240 条预警；每条含 `date_time/event/issued_time/severity/urgency/certainty/country/area_description/region/category/severity_rank`；同名 `_alerts.csv` 为表格版。
- `*_long.csv`：长表 `time,latitude,longitude,value`；海流/海冰可能多 `depth` 列。**各数据集 `time` 单位不同**：`ec_1p` 是 epoch 秒；`smoc/海浪/海冰` 是 `hours since 1950-01-01`，不要直接混用。
- `*_cube.npz`：`numpy.savez` 立方体，键为 `time/latitude/longitude/value`（海流多 `depth`）。**多数是区域子集**：`ec_1p`/`smoc_1p` 为 `15–42°N, 105–130°E`（28×26），`海浪` 为同区域更高分辨率（109×101）；`海冰` 为全球 1°（171×360）。全量数据请用 `.nc`。

**读取与使用建议**

- 读取器：
  - 经典 NetCDF（`ec_1p`、`海冰`）：`xarray.open_dataset(path, engine="scipy")`（或安装 `netcdf4` 后用默认引擎）。
  - HDF5 NetCDF4（`smoc_1p`、`海浪`）：需 `netcdf4` 或 `h5netcdf`；当前环境只有 `xarray`+`scipy`，直接读会报找不到后端。
- 时间转换：

```python
import pandas as pd

# ec_1p：epoch 秒
t = pd.to_datetime(epoch_seconds, unit="s", utc=True)
# smoc / 海浪 / 海冰：1950-01-01 起的小时数
t = pd.Timestamp("1950-01-01", tz="UTC") + pd.to_timedelta(hours, unit="h")
```

- 单位：样例风/流为 m/s，路由内部为节，需 `×1.9438445`；波高 m、周期 s、波向为来向（degree）。
- 坐标：经度多为 `-180..180`，如路由内部用 `0..360` 需统一；纬度升/降序需先确认再插值。
- 映射：
  - `ec_1p` → `WindField`（10 m U/V）；`smoc_1p` → `CurrentField`（表层 U/V）；`海浪` → `WaveField`（浪高限制）。
  - `海冰` → 可选危险区/障碍（按密集度或厚度阈值）；`台风`/`寒潮` → 场景/告警输入，不是风场。
- 测试建议：用 `ec_1p` 的 65 个时次测时间插值；用 `smoc_1p` 的 241 小时测流场；用 `海浪` 测 `maxWaveHeight` 过滤；数据缺失时跳过。

**CLI 示例（NetCDF 适配器）**

```bash
qtvlm-route route \
  --wind-nc "$QTVLM_SAMPLE_DATA/ec_1p/WIND_PRES_2025061100_f*.nc" \
  --polar polar/boat_A35.csv \
  --start 15.0,109.0 --end 20.0,115.0 \
  --start-time 2025-06-11T00:00:00Z \
  --out route.json
```

具体选项名以最终实现为准；要点是 CLI 同时支持 GRIB 与 NetCDF 适配器，且样例数据路径可由配置/环境变量覆盖。

### 8.10 当前 Python 实现状态

代码位置：`qtvlm_router/`；CLI 入口 `qtvlm-route` 与 `python -m qtvlm_router`；使用说明见 `qtvlm_router/README.md`。

**已实现**

- 正向单次等时线路由：扇区生成、双步快速推进、BVMG/`cos` 限速、流矢量叠加、风/流重采样、接近终点收敛、三角形/邻点/凸包形状剪枝、风速/浪高限制、GeoJSON 海岸线/障碍检查、尾流剪枝、去折叠、抽稀、平滑、`isBroken` 标记、VAC route module、Newton 修正、到达判定与父链回溯。
- CLI：`route`、`validate`、`polar-info`；JSON/GeoJSON/CSV 输出；合成均匀风场；经典/HDF5 NetCDF 适配器；可选 cfgrib GRIB 适配器。
- 测试：`uv run pytest -v --tb=short`（单元测试在 `tests/unit/`，CLI 测试在 `tests/integration/`）。

**尚未实现（后续可按第 7 节继续）**

- 反向等时线/最晚出发包络、备选路由、多段路由、pivot 路由、`convertToRoute`/POI 导出。
- 逐像素复刻屏幕空间的 `shapeIso`/尾流几何：Python 版使用固定离屏 Mercator 投影 + 凸包近似，尾流楔形做了对称化。
- GUI 专用开关（`visibleOnly`、`autoZoom`、显示选项）有意关闭。
- `hole_mode_any_rejection` 默认 `false`（仅在全部候选被拒时重启全扇区），原版是任一候选被拒即重启；需要严格对齐时可开启。

**快速验证**

```bash
uv run pytest -v --tb=short
uv run qtvlm-route route --config examples/route.toml
```

---

## 9. 源码索引

| 功能 | 位置 |
|---|---|
| `ROUTAGE` 构造函数 / 默认值 | `src/routage.cpp:828-928`，键值 `878-901` |
| 参数持久化 | `src/routage.cpp:986-1009` |
| `calculate()` | `src/routage.cpp:982-1156` |
| 自动缩放 | `src/routage.cpp:1077-1153` |
| `slot_calculate()` | `src/routage.cpp:1177-2688` |
| 父点预扫描 | `src/routage.cpp:1367-1422` |
| 扇区收敛 | `src/routage.cpp:1441-1475` |
| 候选创建/并行 | `src/routage.cpp:1543-1607` |
| 海岸/障碍/风速/浪高过滤 | `src/routage.cpp:1617-1679` |
| 洞模式重启 | `src/routage.cpp:1646-1707` |
| 清理调用顺序 | `src/routage.cpp:1767-1823` |
| 平滑 | `src/routage.cpp:1830-1873` |
| 终检循环 | `src/routage.cpp:1881-2110` |
| 构建新等时线 / `isBroken` | `src/routage.cpp:2138-2268` |
| 到达测试 | `src/routage.cpp:2397-2418` |
| 选择最快点 | `src/routage.cpp:2420-2457` |
| `drawResult` | `src/routage.cpp:3015-3053` |
| `slot_drawWay` | `src/routage.cpp:3085-3091` |
| `convertToRoute` | `src/routage.cpp:3108-3272` |
| `checkIsoCrossingPreviousSegments` | `src/routage.cpp:3280-3345` |
| `epuration` | `src/routage.cpp:3421-3580` |
| `removeCrossedSegments` | `src/routage.cpp:3582-3752` |
| `finalEpuration` | `src/routage.cpp:394-541` |
| `pruneWake` | `src/routage.cpp:2832-2913` |
| `calculateCaps` | `src/routage.cpp:3951-3961` |
| `findPointThreaded` | `src/routage.cpp:65-367` |
| `findRoute` | `src/routage.cpp:542-652` |
| `routeFunction` / 导数 | `src/routage.cpp:653-675` |
| `calculateTimeRoute` | `src/routage.cpp:676-826` |
| `getTimeStep` | `src/routage.cpp:4126-4138` |
| 反向 `calculateInverse` | `src/routage.cpp:4139-4157` |
| `showIsoRoute` | `src/routage.cpp:4158-4526` |
| `calculateAlternative` | `src/routage.cpp:4824-4941` |
| `calculateShapeIso` | `src/routage.cpp:4979-5146` |
| `Polar::getSpeed` / `myGetSpeed` | `src/Polar.cpp:396-409` / `411-477` |
| `Polar::getBvmgUp/Down` | `src/Polar.cpp:352-394` |
| `DataManager::getInterpolatedWind/Current` | `src/DataManager.cpp:311-339` |
| GRIB 时间括号 | `src/Grib.cpp:363-383`，插值 `385-575` |
| 空间伪 Hermite | `src/GribRecord.cpp:217-355` |
| 四角 `getValue_TWSA` | `src/GribRecord.cpp:126-211` |
| 单位换算 | `src/GribRecord.cpp:65-83` |
| 矢量插值三模式 | `src/interpolation.cpp:51-183`，`203-520`，`577-749` |
| 大圆/恒向线 | `src/Orthodromie.cpp:44-73`，`175-195` |
| 罗盘矢量合成 | `src/Util.h:184-195` |
| 中纬位移 | `src/Util.h:210-237` |
| 三角形方向 | `src/Triangle.cpp:14-19`，`Triangle.h:54-57` |
| 海岸线相交 | `src/GshhsPolyReader.h:126-201` |
| 障碍相交 | `src/Barrier.cpp:316-328`，`src/BarrierSet.cpp:63-69` |
| 对话框参数 | `src/Dialogs/DialogRoutage.cpp:51-521` |

---

## 10. 验证清单与单轮算例

### 10.1 公式数值抽查

建议在 Python 中用以下输入与 C++ 代码逐项比对：

1. **中纬位移**：`lat=0, lon=0, heading=90°, distance=5 nm` → 预期 `lat=0`，`lon≈0.08333°`（赤道处 1 nm ≈ 1 分经度）。
   - 用 2.4 的公式：`d=rad(5/60)=0.00145444`，`new_lat=0`，`t_lat=0`，`new_lon=0.00145444 rad=0.08333°`。
2. **大圆距离**：`(0,0)→(0,1°N)` → `distance≈60.1 nm`（`6378/1.852 * acos(sin0*sin1°+cos0*cos1°*1)`）。
3. **伪 Hermite**：单元四角 `x00=0,x10=10,x01=0,x11=10`，`dx=0.5,dy=0.5` → `dx'=dy'=0.5`，结果 5。
4. **BVMG 缩放**：`limit=30°, angle=20°, polar(30°)=6 kn` → `6*cos30/cos20≈5.53 kn`。
5. **`getTimeStep`**：默认参数、首圈、未接近终点 → `30 - 300/60 = 25 min`。
6. **扇区点数**：`range=180, step=3` → `2*30+1=61` 个航向（从 +90° 到 −90°）。

### 10.2 单轮算例（示意）

假设：

- 起点 `(0°, 0°)`，终点 `(0°, 1°E)`。
- 极曲线在 10 kn 风、TWA 90° 时船速 5 kn；无流。
- `angleStep=90°`（仅为演示），`capArrival=0°`，`timeStep=60 min`，`useRouteModule=false`。
- 父点风 `wind_angle=0°`（北风来向），`wind_speed=10 kn`。

`calculateCaps` 生成 `[+90°, 0°, -90°]`（顺序从 +90° 到 −90°）。

对 `cap=0°`：

- `twa = 0°`；`getBvmgUp(10)` 假设为 30°；`|0|<30` → `bs = polar(30°) * |cos30/cos0|`。若 `polar(30°)=5 kn`，则 `bs≈4.33 kn`。
- 两个子步各走 `4.33*60/60=4.33 nm`；位置共向北约 8.66 nm ≈ 0.1444°。
- 构建等时线时 ETA 只记 60 分钟（一个时间步）。
- `distOrigin` 被覆盖为父点到该点的大圆距离（约 8.66 nm），`capOrigin=0°`。
- `distArrival` 约 `1° - 0° = 60 nm`（纬度不变，经度差 1°）；`capArrival=90°`。

对 `cap=90°`：

- `twa=90°`，不走 BVMG 分支，`bs=polar(90°)=5 kn`；两步共 10 nm ≈ 0.1667° 东。
- `distArrival≈59.83 nm`。

对 `cap=-90°` 同理向西。

三条候选都通过基础检查后，进入清理。这个算例可用于验证：双步距离、ETA 覆盖、BVMG 缩放、`distOrigin` 覆盖。

### 10.3 核对清单

- [ ] 所有参数默认值与 `routage.cpp:878-901` 一致。
- [ ] `getTimeStep` 的 24h/`approaching`/首圈 `vacLen` 规则一致。
- [ ] 扇区中心是 `capArrival`，输出顺序从最左到最右。
- [ ] 快速模型走 2 步、ETA 只记 1 步，并有 route module 修正。
- [ ] BVMG 限角 + `cos` 缩放、`twa != 90` 条件一致。
- [ ] 流叠加用 `A360(current_angle+180)`。
- [ ] 位移公式与 2.4 一致（或明确改用大圆）。
- [ ] 三角形剪枝的屏幕坐标/符号约定一致。
- [ ] 海岸/障碍检查在正确的坐标系；Python 用真实几何时注明差异。
- [ ] 清理顺序与抽稀目标公式一致。
- [ ] 到达半径 `maxSpeed*1.1*timeStep/60`、直线无阻挡、route module ≤1 步。
- [ ] 结果回溯沿 `origin` 到 `isStart`。
- [ ] 反向/备选/多段/pivot/转换模式的语义与第 7 节一致。
- [ ] CLI 无 UI：不依赖 Qt/图形环境，`--help`/`--version`、JSON 输出 schema 与退出码完整。
- [ ] CLI 固定 `visibleOnly=false`、跳过 `autoZoom`、`routageOrtho=true`；海岸/障碍使用真实几何。
- [ ] 迁移友好：核心库可独立 `import`、无全局状态、所有路径/时间显式，CLI 与库调用结果一致。
- [ ] 样例数据：`ec_1p` 风场、`smoc_1p` 流场、`海浪` 波高可被对应适配器读取；数据缺失时测试自动跳过。
