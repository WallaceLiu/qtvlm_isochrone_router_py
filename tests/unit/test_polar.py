"""极曲线解析、双线性查表与 BVMG 测试。"""

import os
import tempfile
import unittest

from qtvlm_router.polar import Polar

POLAR = """TWA\\TWS;0;10;20
0;0;0;0
45;0;3;4
90;0;5;8
135;0;4;6
180;0;2;3
"""


class PolarTest(unittest.TestCase):
    """极曲线测试。"""

    def setUp(self):
        handle = tempfile.NamedTemporaryFile("w", suffix=".csv", delete=False)
        handle.write(POLAR)
        handle.close()
        self.path = handle.name
        self.polar = Polar.load(self.path)

    def tearDown(self):
        os.unlink(self.path)

    def test_lookup(self):
        self.assertAlmostEqual(self.polar.speed(10.0, 90.0), 5.0, places=6)
        self.assertAlmostEqual(self.polar.speed(10.0, 67.5), 4.0, places=6)
        self.assertAlmostEqual(self.polar.speed(20.0, 90.0), 8.0, places=6)

    def test_bvmg(self):
        self.assertAlmostEqual(self.polar.bvmg_up(10.0), 45.0, places=3)
        self.assertAlmostEqual(self.polar.bvmg_down(10.0), 144.5, places=1)

    def test_coefficient(self):
        scaled = Polar.load(self.path, coeff=1.1)
        self.assertAlmostEqual(scaled.speed(10.0, 90.0), 5.5, places=6)

    def test_info(self):
        info = self.polar.info()
        self.assertEqual(info["max_speed"], 8.0)
        self.assertEqual(info["twa_range"], [0.0, 180.0])


if __name__ == "__main__":
    unittest.main()
