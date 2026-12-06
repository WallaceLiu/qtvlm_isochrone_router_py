"""等时线路由端到端单元测试（合成风场 + 极曲线）。"""

import os
import tempfile
import unittest

from qtvlm_router.obstacles import SegmentSet
from qtvlm_router.params import RoutageParams
from qtvlm_router.polar import Polar
from qtvlm_router.propulsion import ConstantSpeedModel
from qtvlm_router.router import IsochroneRouter
from qtvlm_router.wind import UniformWind

POLAR = """TWA\\TWS;0;10;20
0;0;0;0
45;0;3;4
90;0;5;8
135;0;4;6
180;0;2;3
"""


class RouterTest(unittest.TestCase):
    def setUp(self):
        handle = tempfile.NamedTemporaryFile("w", suffix=".csv", delete=False)
        handle.write(POLAR)
        handle.close()
        self.path = handle.name
        self.polar = Polar.load(self.path)
        self.start_time = 1_735_689_600.0  # 2025-01-01T00:00:00Z

    def tearDown(self):
        os.unlink(self.path)

    def test_eastbound_uniform_wind(self):
        params = RoutageParams(
            start_time=self.start_time,
            angle_step=10.0,
            explo=10,
            max_isochrones=40,
            use_route_module=True,
        )
        router = IsochroneRouter(
            params,
            self.polar,
            UniformWind(10.0, 0.0),  # 10 kt from the north
            start_lon=0.0,
            start_lat=0.0,
            arrival_lon=0.5,
            arrival_lat=0.0,
        )
        result = router.compute()
        self.assertTrue(result.arrived, msg=str(result.warnings))
        self.assertGreaterEqual(len(result.points), 2)
        self.assertAlmostEqual(result.points[0].lon, 0.0, places=6)
        self.assertAlmostEqual(result.points[0].lat, 0.0, places=6)
        self.assertLess(abs(result.points[-1].lon - 0.5), 0.2)
        # 30 nm at 5 kt is about 6 h; allow a generous tolerance.
        self.assertLess(abs((result.final_eta - self.start_time) - 6 * 3600), 3 * 3600)

    def test_cargo_constant_speed(self):
        params = RoutageParams(
            start_time=self.start_time,
            angle_step=10.0,
            explo=10,
            max_isochrones=40,
            use_route_module=True,
        )
        router = IsochroneRouter(
            params,
            None,
            UniformWind(10.0, 0.0),
            start_lon=0.0,
            start_lat=0.0,
            arrival_lon=0.5,
            arrival_lat=0.0,
            propulsion=ConstantSpeedModel(5.0, 8.0),
        )
        result = router.compute()
        self.assertTrue(result.arrived)
        self.assertGreaterEqual(len(result.points), 2)
        self.assertLess(abs((result.final_eta - self.start_time) - 6 * 3600), 3 * 3600)

    def test_barrier_avoidance(self):
        params = RoutageParams(
            start_time=self.start_time,
            angle_step=10.0,
            explo=10,
            max_isochrones=40,
            use_route_module=True,
        )
        barrier = SegmentSet([((0.25, -0.1), (0.25, 0.1))])
        router = IsochroneRouter(
            params,
            self.polar,
            UniformWind(10.0, 0.0),
            start_lon=0.0,
            start_lat=0.0,
            arrival_lon=0.5,
            arrival_lat=0.0,
            barriers=barrier,
        )
        result = router.compute()
        self.assertGreaterEqual(len(result.points), 2)
        for a, b in zip(result.points, result.points[1:]):
            self.assertFalse(barrier.crosses(a.lon, a.lat, b.lon, b.lat))

    def test_no_wind_range(self):
        handle = tempfile.NamedTemporaryFile("w", suffix=".csv", delete=False)
        handle.write(POLAR)
        handle.close()
        try:
            polar = Polar.load(handle.name)
            params = RoutageParams(start_time=self.start_time, max_isochrones=3)
            router = IsochroneRouter(
                params,
                polar,
                UniformWind(10.0, 0.0),
                start_lon=0.0,
                start_lat=0.0,
                arrival_lon=0.5,
                arrival_lat=0.0,
            )
            router.wind.min_time = self.start_time + 10 * 3600
            router.wind.max_time = self.start_time + 11 * 3600
            result = router.compute()
            self.assertFalse(result.arrived)
        finally:
            os.unlink(handle.name)


if __name__ == "__main__":
    unittest.main()
