# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project overview

qtVlm 3.4 (2013 snapshot): a monolithic Qt/C++ desktop application for marine navigation and weather routing, used with the Virtual Loup de Mer (VLM) online sailing game and for real-boat navigation. Build system is qmake (no CMake); the same sources support Qt4 and Qt5. This checkout is not a git repository. The C++ application has no automated tests, CI, or lint configuration; the separate CLI-first Python reimplementation under `qtvlm_router/` uses pytest, ruff, and mypy (see [Python router](#python-router-qtvlm_router)).

## Build and run

From the repository root:

- Full build (bundled libs, then app): `make`
- App-only rebuild after the libs exist: `cd src && qmake CONFIG+=release && make`
- Clean all targets: `make clean`
- AddressSanitizer build: `cd src && qmake CONFIG+=asan && make`
- Install (Unix only; edit `prefix` in `Makefile` first): `make install`

`make` builds the bundled static libraries in `src/libs/*` into `src/libs/build`, then builds `src/qtVlm.pro` with `CONFIG+=release`. The binary is written to the repository root (`DESTDIR = ../`): `qtVlm` on Linux, `qtVlm.app` on macOS.

There are no `.qrc` resources; paths are resolved relative to the executable directory. To run from the build tree, `base_dir/{img,icon,polar,dataColors.dat,export.xsd}` and `tr/` must sit next to the binary at the repo root. `make install` copies everything except `export.xsd`, which is opened by relative filename (GPX export), so it must be in the working directory. The app auto-creates `grib/`, `maps/`, `tracks/`, `img/flags/`, `img/boats/` and `qtVlm.ini` on first run.

Translations are not rebuilt by `make`: run `lupdate src/qtVlm.pro`, then `lrelease tr/qtVlm_{en,fr,cz,es}.ts`. Language is the `appLanguage` setting (default `fr`); `.qm` files load from `tr/` in the data directory.

## Architecture

### Composition and ownership

`src/main.cpp` does platform setup, sets the working directory, fills the global `appFolder` path map (`extern` in `src/dataDef.h`), creates missing data directories, initializes `Settings`, loads translators, and starts `MainWindow`.

`MainWindow` (QMainWindow) is a thin coordinator. Its `continueSetup()` is the composition root: it creates the shared `Projection`, `MenuBar`, `myCentralWidget`, `StatusBar`, `ToolBar`, the polar list, the boards, and the dialogs, and wires everything in `connectSignals()`.

`myCentralWidget` (`src/mycentralwidget.cpp`, ~4,900 lines) is the de-facto application model/controller: it owns the graphics scene/view, `Terrain`, the map readers, the GRIB `DataManager`, the player/boat/POI/route/routage lists, and most network helpers. Start here when tracing functionality. Many core classes intentionally use lowercase names (`board`, `boardVLM`, `boat`, `boatVLM`, `mapcompass`); do not "fix" this.

`Projection` (`src/Projection.h`) is the shared spherical-Mercator coordinate authority, created once by `MainWindow` and passed by pointer. Conversions (`map2screen`, `map2screenDouble`, `screen2map`) are inline in the header; do not duplicate Mercator math elsewhere.

### Rendering

The map is a `QGraphicsScene` stack: `myScene` + `MyView` (a `QGraphicsView` that freezes screenshot pixmaps during pan/zoom) plus `Terrain`, a `QGraphicsWidget` that caches the entire map and weather layer into one `imgAll` pixmap and blits it in `Terrain::paint()`. After changing what the map shows, trigger `redrawAll()`/`redrawGrib()`; direct scene-item changes need `update()`. Z-order constants live near the top of `src/mycentralwidget.h`.

`MapDataDrawer` paints GRIB colors, wind arrows, isobars, etc. over the cached terrain image, reading fields through `DataManager` and color tables from `dataColors.dat`; raster drawing may use `QtConcurrent::blockingMapped`.

Map sources are separate hard-coded readers rather than a plug-in layer: GSHHS/RANGS shorelines (`GshhsReader`, `GshhsPolyReader`), GIS city/country labels (`GisReader`), BSB/KAP raster charts (`loadImg` + bundled libbsb), manually georeferenced weather-fax images (`faxMeteo`), and GRIB overlays.

### Players, boats and boards

`Player` (`src/Player.h`) is an account: type `BOAT_VLM` (online) owning `QList<boatVLM*>`, or `BOAT_REAL` (local GPS boat) owning a `boatReal*`. `boat` is the drawable `QGraphicsWidget`; `boatVLM` adds the VLM HTTP API, `boatReal` adds an NMEA serial-GPS receiver thread.

`boardVLM` and `boardReal` are QWidget dashboards; `board` is a dock manager that instantiates both and shows the one matching the selected player type. `board` is **not** a base class of the other two. `Dialogs/BoardVlmNew` is an alternative VLM dashboard selected by `MainWindow::loadBoard()`.

### GRIB

`Grib` (QObject) is a factory returning `GribV1` or `GribV2`; their `GribV1Record`/`GribV2Record` objects are indexed by parameter/level key and valid time. GRIB1 is decoded in-process and transparently supports raw, gzip and bzip2 files (via `zuFile`); it accepts only regular lat/lon grids with simple packing. GRIB2 uses bundled `g2clib` + `jasper` (JPEG2000); only product template 0, grid template 0, and data templates 0 or 40 are supported, and there is no gz/bz2 support.

`DataManager` owns exactly two `Grib` objects — weather and currents — and nothing else (not maps, POIs, or boats); it is not a singleton. Spatial interpolation is a smoothed bilinear ("pseudo-hermite") over the four grid corners; temporal interpolation is linear between bracketing records. Wind/current vector interpolation has three selectable modes (`INTERPOLATION_TWSA`, `_SELECTIVE_TWSA`, `_HYBRID`) in `src/interpolation.cpp`.

Units are normalized during load (`GribRecord::unitConversion`): wind/current m/s → knots, precipitation → mm/h; pressure stays Pa and temperature Kelvin (display converts). Routing always samples 10 m wind and mean-sea-level current; other levels are display-only.

### Routing

Two distinct engines:

- `ROUTAGE` (`src/routage.cpp`, ~5,100 lines) — isochrone weather router from start to destination. For each live `vlmPoint` it builds a heading fan (`calculateCaps`) and advances candidates using polar speed and current over a time step (`findPointThreaded`), then prunes by triangle orientation, self-intersection, coastline crossing, barriers, and wind limits. An optional route module (`findRoute` → `calculateTimeRoute`, Newton–Raphson) re-solves each step. Cleanup/epuration bounds the point count; each isochrone is a `vlmLine` whose points link to their parents via `origin`. `drawResult` walks the parents back to produce the path; `convertToRoute` turns it into a `ROUTE` with one POI per path point.
- `ROUTE` (`src/route.cpp`) — ordered-waypoint simulator (VBVMG/BVMG/ortho nav modes) computing ETA/stats, and the object a routage is converted into.

`Polar` loads CSV polars from `polar/`, does bilinear speed lookup, and exposes best-VMG angles used for upwind/downwind limits. `Barrier`/`BarrierSet` are user-drawn no-go lines checked by the router. `Orthodromie`, `Triangle::orientation`, `Segment`, `Polygon`, and `triangulation` are computational-geometry helpers; the `Segment` defined in `src/IsoLine.cpp` is a different, unrelated type for weather contours.

### Persistence

- `appFolder` — global `QMap<QString,QString>` of data directories (`src/main.cpp`, declared in `src/dataDef.h`).
- `Settings` (`src/settings.cpp`) — static wrapper over one `QSettings` (`qtVlm.ini`), with groups `main`, `main_BOAT_VLM`, `main_BOAT_REAL`; writes eagerly.
- `userFiles/boatAcc.dat` — XML via `xmlBoatData`: players, races, boats, barrier keys (passwords base64-encoded).
- `userFiles/poi.dat` — XML subtree shared by `POI`, `ROUTE`, and `BarrierSet`; written in `myCentralWidget`'s destructor.

### Networking

`inetConnexion` owns a single `QNetworkAccessManager`; `inetClient` is a mix-in for requests (often blocking via `processEvents`). Services: VLM API on `v-l-m.org` (profiles, boat state, tracks, pilot commands, rankings), `grib.v-l-m.org` GRIB downloads, legacy `zygrib.org` GRIB requests, `virtual-winds.org` for map packs and version checks. SailDocs GRIB requests are `mailto:` links, not HTTP.

### UI conventions

Dialogs use multiple inheritance — `class X : public QDialog, public Ui::Y_ui` — call `setupUi(this)`, and use old-style `SIGNAL()/SLOT()` connects. Forms live in `src/Ui/*.ui`, dialog code in `src/Dialogs/`. All user-visible strings use `tr()`.

### Qt4/Qt5 and platform branches

`src/qtVlm.pro` auto-detects Qt5 and defines `QT_V5`, which selects Qt5 `QtWidgets/...` includes, the QtConcurrent API, and the `Qt5ExtSerialPort` library; preserve the Qt4 branches when editing shared code. Platform defines: `__TERRAIN_QIMAGE` (Linux) vs `__TERRAIN_QPIXMAP` (Windows/macOS) choose offscreen buffer types; `__MAC_QTVLM`, `__WIN_QTVLM`, `__UNIX_QTVLM` guard path/UI quirks. `__ANDROIDD__` is referenced in code but not defined by this project file. `__QTVLM_WITH_TEST` (commented out in `src/dataDef.h`) enables debug dialogs and validation checks.

## Verification

### C++ application

There is no C++ test suite or CI. Verify C++ changes by building and exercising the app; the closest built-in aids are `DialogGribValidation` (under `__QTVLM_WITH_TEST`) for interpolation checks and the startup benchmark that runs when `base_dir/img/benchmark.grb` is present. `CONFIG+=asan` builds are supported.

### Python router

```bash
uv run pytest -v --tb=short
uv run ruff check .
uv run mypy qtvlm_router
```

Unit tests live in `tests/unit/`; CLI/sample-data tests live in `tests/integration/`.

## andrej-karpathy-skills

1. Think Before Coding
Don't assume. Don't hide confusion. Surface tradeoffs.

Before implementing:

State your assumptions explicitly. If uncertain, ask.
If multiple interpretations exist, present them - don't pick silently.
If a simpler approach exists, say so. Push back when warranted.
If something is unclear, stop. Name what's confusing. Ask.
2. Simplicity First
Minimum code that solves the problem. Nothing speculative.

No features beyond what was asked.
No abstractions for single-use code.
No "flexibility" or "configurability" that wasn't requested.
No error handling for impossible scenarios.
If you write 200 lines and it could be 50, rewrite it.
Ask yourself: "Would a senior engineer say this is overcomplicated?" If yes, simplify.

3. Surgical Changes
Touch only what you must. Clean up only your own mess.

When editing existing code:

Don't "improve" adjacent code, comments, or formatting.
Don't refactor things that aren't broken.
Match existing style, even if you'd do it differently.
If you notice unrelated dead code, mention it - don't delete it.
When your changes create orphans:

Remove imports/variables/functions that YOUR changes made unused.
Don't remove pre-existing dead code unless asked.
The test: Every changed line should trace directly to the user's request.

4. Goal-Driven Execution
Define success criteria. Loop until verified.

Transform tasks into verifiable goals:

"Add validation" → "Write tests for invalid inputs, then make them pass"
"Fix the bug" → "Write a test that reproduces it, then make it pass"
"Refactor X" → "Ensure tests pass before and after"
For multi-step tasks, state a brief plan:

1. [Step] → verify: [check]
2. [Step] → verify: [check]
3. [Step] → verify: [check]
Strong success criteria let you loop independently. Weak criteria ("make it work") require constant clarification.

## Python router (qtvlm_router)

`qtvlm_router/` is a CLI-first, Qt-free reimplementation of the isochrone router; it is independent of the C++ application. Algorithm reference: `docs/isochrone-routing-analysis.md`; bilingual usage/data/output reference: `qtvlm_router/README.md`.

### Python architecture

- `router.py` — `IsochroneRouter.compute()`: parent pre-scan → heading fan → two-step quick advance → triangle/shape/wind/wave/coast/barrier filters → cleanup (crossed segments, wake, epuration, smoothing) → optional VAC route module → new isochrone → arrival/parent-chain reconstruction.
- `model.py` / `params.py` — `VlmPoint` (parent link via `origin`), `Isochrone`, `RouteResult`; `RoutageParams` mirrors the qtVlm defaults.
- `polar.py` — CSV/POL parsing, bilinear speed lookup, cached best-VMG angles.
- `wind.py` — `WindField` protocol, `UniformWind`, `GridField`/`ScalarGrid`, classic/HDF5 NetCDF and optional cfgrib adapters; pseudo-Hermite space interpolation + linear time interpolation; direction from `atan2(-u, -v)`.
- `projection.py`, `geometry.py`, `obstacles.py` — off-screen Mercator for qtVlm-style screen-space pruning; segment/GeoJSON coast and barrier checks.
- `cli.py` / `io.py` — argparse (`route`, `validate`, `polar-info`), TOML/JSON config, JSON/GeoJSON/CSV output.
- `debug.py` — `QTVLM_TRACE=1`-gated stderr tracing of core function parameters; silent by default.
- Tests: `tests/unit/` for math/polar/router; `tests/integration/` for CLI/output. Single test: `uv run pytest tests/unit/test_router.py::RouterTest::test_eastbound_uniform_wind -v`.

Data flow: `ec_1p` 10 m wind → `--wind-nc`; `smoc_1p` surface current (separate eastward/northward files) → `--current-nc`; `海浪` wave height → `--wave-nc` + `--max-wave-height`. Sea ice/typhoon/cold-wave data are scenario inputs, not routing fields. Local sample data: `~/project/routedb_bottomup/data/气象` (outside the repo); run `uv sync --extra netcdf` before reading NetCDF.

Deliberate differences from the C++ implementation: no viewport (`visible_only` unused), `routage_ortho` fixed to great-circle, shape/wake pruning approximated with a convex hull, and `hole_mode_any_rejection` defaults to false. `qtvlm_router/README.md` documents the current scope.

### Commands

```bash
# Lint / format
uv run ruff check .
uv run ruff check . --fix
uv run ruff format .

# Type check
uv run mypy qtvlm_router

# Run tests
uv run pytest -v --tb=short
uv run pytest tests/unit/test_router.py -v          # single unit file
uv run pytest tests/unit/test_router.py::RouterTest::test_eastbound_uniform_wind -v
uv run pytest tests/integration/test_cli.py -v      # CLI/integration

# Run the Python CLI (argparse; --help for usage)
uv run python -m qtvlm_router --help
uv run qtvlm-route route --help
uv run qtvlm-route route --config examples/route.toml

# Debug trace to stderr (default off)
QTVLM_TRACE=1 uv run qtvlm-route route --config examples/route.toml

# Sync the uv environment (optional extras: netcdf / grib)
uv sync
uv sync --extra netcdf
uv sync --extra grib
```

- Package manager: uv with pyproject.toml. Add deps with `uv add <package>`, dev deps with `uv add --dev <package>`. Always use `uv run`. Never use pip directly.
- Lint/formatter: ruff (replaces black/isort/flake8). Line length 120, double quotes, py310 target.
- Type checker: mypy (not strict — disallow_untyped_defs = false).
- pip mirror: Tsinghua ([https://pypi.tuna.tsinghua.edu.cn/simple](https://pypi.tuna.tsinghua.edu.cn/simple)), configured in uv.toml.
- This checkout is not a git repository; no branch/push workflow applies here.


### 指定包管理与虚拟环境

- 使用 uv 管理依赖和虚拟环境（.venv），禁止使用 pip 直接安装。
- 添加依赖：uv add <包名>，开发依赖：uv add --dev <包名>
- 所有命令运行前需激活虚拟环境，或使用 uv run 前缀。

### 强制代码风格与检查

- 使用 ruff 进行 lint 和格式化（替代 black/isort/flake8）。
- 修改后必须通过 uv run ruff check .。
- 类型检查使用 mypy（uv run mypy qtvlm_router），采用非 strict 配置（disallow_untyped_defs = false）。

### 测试框架

- 测试框架使用 pytest，默认运行 uv run pytest -v --tb=short。
- 单元测试文件放在 tests/unit/，集成测试放在 tests/integration/。

### 类型注解规范

- 新代码的公共函数必须包含类型注解（Type Hints），优先使用 collections.abc / 内置泛型而非 typing 旧式泛型。

