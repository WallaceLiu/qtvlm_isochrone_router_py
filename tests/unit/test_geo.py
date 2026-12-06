"""角度与地理基础函数测试。"""

import math
import unittest

from qtvlm_router.angles import a360, wrap180
from qtvlm_router.geo import calculate_sum_vect, dest_point, great_circle


class GeoTest(unittest.TestCase):
    def test_dest_point_equator_east(self):
        """测试在赤道向东移动5度后的经纬度。"""
        lat, lon = dest_point(0.0, 0.0, 90.0, 5.0)
        self.assertAlmostEqual(lat, 0.0, places=9)
        self.assertAlmostEqual(lon, 5.0 / 60.0, places=9)

    def test_dest_point_equator_north(self):
        """测试在赤道向北移动5度后的经纬度。"""
        lat, lon = dest_point(0.0, 0.0, 0.0, 5.0)
        self.assertAlmostEqual(lat, 5.0 / 60.0, places=9)
        self.assertAlmostEqual(lon, 0.0, places=9)

    def test_great_circle_one_degree(self):
        """测试在赤道向东移动1度后的距离和方位角。"""
        distance, bearing = great_circle(0.0, 0.0, 0.0, 1.0)
        self.assertAlmostEqual(distance, 60.1064, places=3)
        self.assertAlmostEqual(bearing, 0.0, places=6)

    def test_vector_sum(self):
        """测试两个速度向量相加后的速度和方位角。"""
        speed, bearing = calculate_sum_vect(0.0, 10.0, 90.0, 10.0)
        self.assertAlmostEqual(speed, math.hypot(10, 10), places=6)
        self.assertAlmostEqual(bearing, 45.0, places=6)

    def test_angles(self):
        """测试角度转换函数。"""
        self.assertAlmostEqual(a360(-1.0), 359.0, places=9)
        self.assertAlmostEqual(wrap180(181.0), -179.0, places=9)


if __name__ == "__main__":
    unittest.main()
