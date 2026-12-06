"""极曲线（帆船性能表）解析与速度查表。

格式与双线性查表沿用 qtVlm 的 ``Polar``：CSV 用 ``;``，POL 用制表符；
首行是 ``TWA\\TWS``，首列是 TWA。TWA 按绝对值处理（左右对称）。
"""

from __future__ import annotations

import bisect
import math
import os
from typing import List, Sequence

from .debug import trace


def _to_float(text: str) -> float:
    """解析极曲线表格中的数字（兼容逗号小数）。"""
    return float(text.strip().strip('"').replace(",", "."))


# 极曲线表：twa/tws 升序，speeds[i_twa][i_tws] 为船速（节）。
class Polar:
    def __init__(
        self, twa: Sequence[float], tws: Sequence[float], speeds: Sequence[Sequence[float]], name: str = ""
    ) -> None:
        """用已解析的 TWA/TWS 表构造极曲线并预计算 BVMG。"""
        self.twa = [float(x) for x in twa]
        self.tws = [float(x) for x in tws]
        self.speeds = [[float(x) for x in row] for row in speeds]
        self.name = name
        self.max_speed = max((max(row) for row in self.speeds), default=0.0)
        self._bvmg_up: List[float] = []
        self._bvmg_down: List[float] = []
        self._precompute_bvmg()

    # ------------------------------------------------------------------ load
    @classmethod
    # 读取 CSV/POL：补 0 节列/0° 行，按 TWA 排序并应用效率系数。
    def load(cls, path: str, coeff: float = 1.0) -> "Polar":
        """从 CSV/POL 文件加载极曲线。

        参数：
          path: 文件路径。
          coeff: 船速缩放系数（极曲线效率）。
        返回：
          Polar 实例。
        """
        with open(path, "r", encoding="utf-8-sig") as handle:
            raw_lines = [line.rstrip("\n\r") for line in handle]
        lines = [line.strip().strip('"') for line in raw_lines if line.strip() and not line.strip().startswith("#")]
        if not lines:
            raise ValueError(f"empty polar file: {path}")

        first = lines[0]
        if ";" in first:
            sep = ";"
        elif "\t" in first:
            sep = "\t"
        elif "," in first:
            sep = ","
        else:
            sep = None

        def split(line: str) -> List[str]:
            """按分隔符切分并去除引号/空白。"""
            return [cell.strip().strip('"') for cell in line.split(sep)]

        header = split(first)
        if not header or not header[0].upper().startswith("TWA"):
            raise ValueError(f"not a polar file (missing TWA/TWS header): {path}")

        tws_values: List[float] = []
        for cell in header[1:]:
            if cell == "":
                continue
            tws_values.append(_to_float(cell))
        if not tws_values:
            raise ValueError(f"polar has no TWS columns: {path}")

        rows: List[tuple[float, List[float]]] = []
        for line in lines[1:]:
            cells = split(line)
            if not cells or cells[0] == "":
                continue
            twa = _to_float(cells[0])
            values = []
            for cell in cells[1:]:
                try:
                    values.append(_to_float(cell) if cell != "" else 0.0)
                except ValueError:
                    values.append(0.0)
            values = (values + [0.0] * len(tws_values))[: len(tws_values)]
            rows.append((twa, values))
        if not rows:
            raise ValueError(f"polar has no data rows: {path}")

        rows.sort(key=lambda item: item[0])
        # TWA 行去重，保留首次出现的值。
        deduped: List[tuple[float, List[float]]] = []
        for twa, values in rows:
            if deduped and abs(twa - deduped[-1][0]) < 1e-9:
                continue
            deduped.append((twa, values))
        twa_values = [row[0] for row in deduped]
        table = [row[1] for row in deduped]

        # 保证存在 0 节 TWS 列（qtVlm 缺失时会插入）。
        if tws_values[0] > 0.0:
            tws_values.insert(0, 0.0)
            for row in table:
                row.insert(0, 0.0)

        # 保证存在 0° TWA 行。
        if twa_values[0] > 0.0:
            twa_values.insert(0, 0.0)
            table.insert(0, [0.0] * len(tws_values))

        # 保证存在 180° 行，供顺风查表使用。
        if twa_values[-1] < 180.0:
            twa_values.append(180.0)
            table.append(list(table[-1]))

        if coeff != 1.0:
            table = [[value * coeff for value in row] for row in table]

        polar = cls(twa_values, tws_values, table, name=os.path.basename(path))
        trace(
            "Polar.load",
            path=path,
            coeff=coeff,
            twa=len(twa_values),
            tws=len(tws_values),
            max_speed=polar.max_speed,
        )
        return polar

    # --------------------------------------------------------------- lookup
    @staticmethod
    def _bracket(table: Sequence[float], value: float) -> tuple[int, int]:
        """返回插值所需的相邻索引 (i1, i2)。"""
        if len(table) == 1:
            return 0, 0
        i2 = bisect.bisect_left(table, value)
        if i2 >= len(table):
            i2 = len(table) - 1
        if i2 <= 0:
            return 0, 0
        if abs(table[i2] - value) < 1e-12:
            return i2, i2
        return i2 - 1, i2

    # 双线性查表：先按 TWA 插值两条 TWS 边，再按 TWS 插值。
    def _speed(self, tws: float, twa: float) -> float:
        """不带 engine 回退的双线性查表。"""
        if not self.speeds:
            return 0.0
        twa = abs(twa)
        tws = max(self.tws[0], min(self.tws[-1], tws))
        twa = max(self.twa[0], min(self.twa[-1], twa))

        i1, i2 = self._bracket(self.twa, twa)
        k1, k2 = self._bracket(self.tws, tws)

        a = self.speeds[i1][k1]
        b = self.speeds[i2][k1]
        c = self.speeds[i1][k2]
        d = self.speeds[i2][k2]

        if i1 == i2:
            inf = a
            sup = c
        else:
            ratio = (twa - self.twa[i1]) / (self.twa[i2] - self.twa[i1])
            inf = a + ratio * (b - a)
            sup = c + ratio * (d - c)

        if sup == inf:
            return inf
        if k1 == k2:
            return (inf + sup) / 2.0
        ratio = (tws - self.tws[k1]) / (self.tws[k2] - self.tws[k1])
        return inf + ratio * (sup - inf)

    # 带 engine 回退的速度查询；路由使用 polar.speed(ws, twa)。
    def speed(
        self,
        tws: float,
        twa: float,
        engine: bool = False,
        min_speed_for_engine: float = 0.0,
        speed_with_engine: float = 4.0,
    ) -> float:
        """查询船速，可选低于阈值时使用发动机速度。

        参数：
          tws/twa: 真风速（节）/真风角（度）。
          engine: 是否启用发动机回退。
          min_speed_for_engine: 触发回退的最低帆速。
          speed_with_engine: 回退速度（节）。
        返回：
          float，船速（节）。
        """
        if tws < 0:
            return 0.0
        value = self._speed(tws, twa)
        if engine and min_speed_for_engine > 0.0 and value < min_speed_for_engine:
            return speed_with_engine
        return value

    # ------------------------------------------------------------- BVMG data
    # 预计算每个 TWS 的最佳 VMG 角：1° 粗扫 + 最优附近 0.1° 细扫。
    def _precompute_bvmg(self) -> None:
        """在 0.1 节 TWS 网格上预计算最佳 VMG 角。

        与 qtVlm 一致：先按 1° TWA 粗扫，再在最优值 ±1° 内以 0.1° 细扫。
        """
        up: List[float] = []
        down: List[float] = []
        for i in range(601):
            ws = i / 10.0
            best_up_v = -1e18
            best_up_a = 0.0
            best_down_v = 1e18
            best_down_a = 180.0

            for twa in range(0, 181):
                speed = self._speed(ws, twa)
                vmg = speed * math.cos(math.radians(twa))
                if vmg > best_up_v:
                    best_up_v = vmg
                    best_up_a = float(twa)
                if vmg < best_down_v:
                    best_down_v = vmg
                    best_down_a = float(twa)

            for center, is_up in ((best_up_a, True), (best_down_a, False)):
                for step in range(-10, 11):
                    candidate_twa = max(0.0, min(180.0, center + step * 0.1))
                    speed = self._speed(ws, candidate_twa)
                    vmg = speed * math.cos(math.radians(candidate_twa))
                    if is_up and vmg > best_up_v:
                        best_up_v = vmg
                        best_up_a = candidate_twa
                    if not is_up and vmg < best_down_v:
                        best_down_v = vmg
                        best_down_a = candidate_twa

            up.append(best_up_a)
            down.append(best_down_a)
        self._bvmg_up = up
        self._bvmg_down = down
        trace("Polar.precompute_bvmg", tws_count=len(up))

    # 上风/下风最佳 VMG 角（度），按 TWS 四舍五入到 0.1 节索引。
    def bvmg_up(self, tws: float) -> float:
        """返回指定 TWS 的上风最佳 VMG 角（度）。

        参数：
        - tws: TWS（节）
        返回：
        - float，上风最佳 VMG 角（度）
        """
        index = int(round(tws * 10.0))
        index = max(0, min(len(self._bvmg_up) - 1, index))
        return self._bvmg_up[index]

    def bvmg_down(self, tws: float) -> float:
        """返回指定 TWS 的下风最佳 VMG 角（度）。

        参数：
         - tws: TWS（节）
         返回：
         - float，下风最佳 VMG 角（度）
        """
        index = int(round(tws * 10.0))
        index = max(0, min(len(self._bvmg_down) - 1, index))
        return self._bvmg_down[index]

    def info(self) -> dict:
        """返回极曲线元数据（范围、最大船速等）。"""
        return {
            "name": self.name,
            "twa_count": len(self.twa),
            "tws_count": len(self.tws),
            "twa_range": [self.twa[0], self.twa[-1]],
            "tws_range": [self.tws[0], self.tws[-1]],
            "max_speed": self.max_speed,
        }
