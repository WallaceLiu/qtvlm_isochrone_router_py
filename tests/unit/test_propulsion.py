"""推进模型测试：常数、速度-功率、气象修正、组合与工厂。"""

import os
import tempfile
import unittest

from qtvlm_router.polar import Polar
from qtvlm_router.propulsion import (
    ConstantSpeedModel,
    SailPolarModel,
    SpeedPowerModel,
    WeatherAdjustedModel,
    WeatherFactorModel,
    create_propulsion,
    cubic_power_curve,
)

"""极曲线数据。
说明：TWA\\TWS;0;10;20字段含义分别为：
- TWA: 风向（度）
- TWS: 风速（节）
- 0: 风速为0时的速度（节）
- 10: 风速为10时的速度（节）
- 20: 风速为20时的速度（节）

计算公式：
- 风速 = TWS * factor
- 风向 = TWA
- 速度 = 风速 * cos(风向 - 船向)
- 方位 = atan2(sin(风向 - 船向), cos(风向 - 船向))

说明：计算公式中的船向是指船的航向。

说明：
0;0;0;0;表示风向0度;0表示风速为0时，风向为0度，速度为0节。
45;0;3;4表示风向45度，风速为10时，速度为3节。
90;0;5;8表示风向90度，风速为20时，速度为5节。
135;0;4;6表示风向135度，风速为30时，速度为4节。
180;0;2;3表示风向180度，风速为40时，速度为2节。

"""
POLAR = """TWA\\TWS;0;10;20
0;0;0;0
45;0;3;4
90;0;5;8
135;0;4;6
180;0;2;3
"""

"""天气数据。
说明：TWS,TWA,wave_height,wave_rel,factor字段含义分别为：
- TWS: 风速（节）
- TWA: 风向（度）
- wave_height: 波高（米）
- wave_rel: 波向（度）
- factor: 修正系数
"""
WEATHER = """tws,twa,wave_height,wave_rel,factor
10,0,2,0,0.90
20,0,2,0,0.80
10,0,2,180,1.00
20,0,2,180,0.90
"""


class PropulsionTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        """临时目录。"""
        self.polar_path = os.path.join(self.tmp.name, "boat.csv")
        """极曲线文件路径。"""
        with open(self.polar_path, "w", encoding="utf-8") as handle:
            handle.write(POLAR)
        """天气文件路径。"""
        self.weather_path = os.path.join(self.tmp.name, "weather.csv")
        with open(self.weather_path, "w", encoding="utf-8") as handle:
            handle.write(WEATHER)

    def tearDown(self):
        self.tmp.cleanup()

    def test_constant_model(self):
        """测试常速模型。"""
        model = ConstantSpeedModel(12.0, 14.0)
        self.assertFalse(model.is_sail)
        self.assertEqual(model.max_speed, 14.0)
        self.assertEqual(model.speed(20.0, 45.0), 12.0)
        self.assertEqual(model.bvmg_up(10.0), 0.0)
        self.assertEqual(model.bvmg_down(10.0), 180.0)
        self.assertEqual(model.describe()["type"], "constant")

    def test_speed_power_service_and_power(self):
        """测试速度-功率模型。"""
        curve = [[6.0, 2500.0], [10.0, 7000.0], [12.0, 9000.0], [14.0, 13000.0]]
        service = SpeedPowerModel(
            max_speed=14.0,
            service_speed=12.0,
            power_curve=curve,
            mode="service",
            sea_margin=0.1,
        )
        self.assertAlmostEqual(service.speed(10.0, 45.0), 10.8, places=6)
        power = SpeedPowerModel(
            max_speed=14.0,
            power_curve=curve,
            mode="power",
            max_power=7000.0,
            sea_margin=0.1,
        )
        self.assertAlmostEqual(power.speed(10.0, 45.0), 9.0, places=6)

    def test_cubic_power_curve(self):
        """测试三次方经验速度-功率曲线。"""
        curve = cubic_power_curve(12.0, 9000.0, 14.0)
        values = {speed: power for speed, power in curve}
        self.assertAlmostEqual(values[6.0], 1125.0, places=6)
        self.assertAlmostEqual(values[12.0], 9000.0, places=6)
        model = create_propulsion(
            {
                "type": "speed_power",
                "max_speed": 14.0,
                "service_speed": 12.0,
                "mode": "service",
                "power_curve": "cubic",
                "reference_speed": 12.0,
                "reference_power": 9000.0,
            }
        )
        self.assertAlmostEqual(model.speed(10.0, 45.0), 12.0, places=6)
        self.assertEqual(model.describe()["power_curve_source"], "cubic")
        with self.assertRaises(ValueError):
            create_propulsion(
                {
                    "type": "speed_power",
                    "max_speed": 14.0,
                    "service_speed": 12.0,
                    "power_curve": "cubic",
                }
            )

    def test_weather_factor_and_composition(self):
        """测试天气因子模型。"""
        weather = WeatherFactorModel.load(self.weather_path)
        self.assertAlmostEqual(
            weather.factor(15.0, 0.0, wave_height=2.0, wave_dir=0.0, heading=0.0),
            0.85,
            places=6,
        )
        self.assertAlmostEqual(
            weather.factor(15.0, 0.0, wave_height=2.0, wave_dir=180.0, heading=0.0),
            0.95,
            places=6,
        )
        self.assertEqual(weather.factor(15.0, 0.0), 1.0)

        base = ConstantSpeedModel(12.0, 14.0)
        adjusted = WeatherAdjustedModel(base, weather)
        self.assertFalse(adjusted.is_sail)
        self.assertAlmostEqual(
            adjusted.speed(15.0, 0.0, wave_height=2.0, wave_dir=0.0, heading=0.0),
            10.2,
            places=6,
        )
        self.assertEqual(adjusted.describe()["type"], "weather_adjusted")

    def test_sail_wrapper(self):
        """测试帆船模型。"""
        polar = Polar.load(self.polar_path)
        model = SailPolarModel(polar)
        self.assertTrue(model.is_sail)
        self.assertAlmostEqual(model.speed(10.0, 90.0), polar.speed(10.0, 90.0))
        self.assertAlmostEqual(model.bvmg_up(10.0), polar.bvmg_up(10.0))
        self.assertEqual(model.describe()["type"], "sail_polar")

    def test_factory_and_validation(self):
        """测试工厂和验证。"""
        model = create_propulsion({"type": "constant", "service_speed": 12.0, "max_speed": 14.0})
        self.assertEqual(model.describe()["type"], "constant")
        with self.assertRaises(ValueError):
            create_propulsion({"type": "constant", "service_speed": 12.0})
        with self.assertRaises(ValueError):
            create_propulsion(
                {
                    "type": "sail_polar",
                    "polar": self.polar_path,
                    "weather": {"type": "table", "table": self.weather_path},
                }
            )
        adjusted = create_propulsion(
            {
                "type": "constant",
                "service_speed": 12.0,
                "max_speed": 14.0,
                "weather": {"type": "table", "table": self.weather_path},
            }
        )
        self.assertEqual(adjusted.describe()["type"], "weather_adjusted")


if __name__ == "__main__":
    unittest.main()
