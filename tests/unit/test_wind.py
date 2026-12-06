"""风/流/浪网格插值测试。"""

import unittest

import numpy as np

from qtvlm_router.wind import GridField, ScalarGrid


class GridTest(unittest.TestCase):
    def setUp(self):
        self.times = [0.0, 3600.0]
        self.lats = [0.0, 1.0]
        self.lons = [0.0, 1.0]
        self.u = np.array(
            [
                [[3.0, 3.0], [3.0, 3.0]],
                [[6.0, 6.0], [6.0, 6.0]],
            ]
        )
        self.v = np.zeros_like(self.u)

    def test_wind_interpolation(self):
        field = GridField(self.times, self.lats, self.lons, self.u, self.v)
        speed, direction = field.sample(0.5, 0.5, 0.0)
        self.assertAlmostEqual(speed, 3.0, places=6)
        self.assertAlmostEqual(direction, 270.0, places=6)
        speed, direction = field.sample(0.5, 0.5, 1800.0)
        self.assertAlmostEqual(speed, 4.5, places=6)
        self.assertAlmostEqual(direction, 270.0, places=6)
        self.assertIsNone(field.sample(0.5, 0.5, -1.0))
        self.assertIsNone(field.sample(5.0, 5.0, 0.0))

    def test_current_mode(self):
        field = GridField(self.times, self.lats, self.lons, self.u, self.v, as_current=True)
        self.assertIsNone(field.sample(0.5, 0.5, 0.0))
        speed, direction = field.current(0.5, 0.5, 0.0)
        self.assertAlmostEqual(speed, 3.0, places=6)
        self.assertAlmostEqual(direction, 270.0, places=6)

    def test_scalar_grid(self):
        wave = np.array(
            [
                [[1.0, 1.0], [1.0, 1.0]],
                [[2.0, 2.0], [2.0, 2.0]],
            ]
        )
        field = ScalarGrid(self.times, self.lats, self.lons, wave)
        self.assertAlmostEqual(field.sample(0.5, 0.5, 1800.0), 1.5, places=6)

    def test_scalar_grid_wave_direction(self):
        wave = np.array([[[1.0, 1.0], [1.0, 1.0]], [[2.0, 2.0], [2.0, 2.0]]])
        direction = np.array([[[90.0, 90.0], [90.0, 90.0]], [[180.0, 180.0], [180.0, 180.0]]])
        field = ScalarGrid(self.times, self.lats, self.lons, wave, direction=direction)
        self.assertAlmostEqual(field.wave_dir_at(0.5, 0.5, 0.0), 90.0, places=6)
        self.assertAlmostEqual(field.wave_dir_at(0.5, 0.5, 3600.0), 180.0, places=6)
        self.assertIsNone(ScalarGrid(self.times, self.lats, self.lons, wave).wave_dir_at(0.5, 0.5, 0.0))


if __name__ == "__main__":
    unittest.main()
