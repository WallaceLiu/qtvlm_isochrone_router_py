"""CLI 端到端、配置与输出格式测试。"""

import json
import os
import tempfile
import unittest

from qtvlm_router.cli import main

POLAR = """TWA\\TWS;0;10;20
0;0;0;0
45;0;3;4
90;0;5;8
135;0;4;6
180;0;2;3
"""


class CliTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.polar = os.path.join(self.tmp.name, "boat.csv")
        with open(self.polar, "w", encoding="utf-8") as handle:
            handle.write(POLAR)
        self.out = os.path.join(self.tmp.name, "route.json")

    def tearDown(self):
        self.tmp.cleanup()

    def test_route_json(self):
        code = main(
            [
                "route",
                "--uniform-wind",
                "10,0",
                "--polar",
                self.polar,
                "--start",
                "0,0",
                "--end",
                "0,0.5",
                "--start-time",
                "2025-01-01T00:00:00Z",
                "--angle-step",
                "10",
                "--max-isochrones",
                "40",
                "--out",
                self.out,
                "--quiet",
            ]
        )
        self.assertEqual(code, 0)
        with open(self.out, encoding="utf-8") as handle:
            payload = json.load(handle)
        self.assertEqual(payload["schema_version"], 1)
        self.assertTrue(payload["arrived"])
        self.assertGreaterEqual(len(payload["route"]), 2)

    def test_geojson_output(self):
        out = os.path.join(self.tmp.name, "route.geojson")
        code = main(
            [
                "route",
                "--uniform-wind",
                "10,0",
                "--polar",
                self.polar,
                "--start",
                "0,0",
                "--end",
                "0,0.5",
                "--start-time",
                "2025-01-01T00:00:00Z",
                "--angle-step",
                "10",
                "--max-isochrones",
                "40",
                "--out",
                out,
                "--format",
                "geojson",
                "--quiet",
            ]
        )
        self.assertEqual(code, 0)
        with open(out, encoding="utf-8") as handle:
            payload = json.load(handle)
        self.assertEqual(payload["type"], "Feature")
        self.assertEqual(payload["geometry"]["type"], "LineString")
        self.assertGreaterEqual(len(payload["geometry"]["coordinates"]), 2)

    def test_cargo_constant_ship_config(self):
        config = os.path.join(self.tmp.name, "ship.toml")
        with open(config, "w", encoding="utf-8") as handle:
            handle.write('[propulsion]\ntype = "constant"\nservice_speed = 5.0\nmax_speed = 8.0\n')
        code = main(
            [
                "route",
                "--uniform-wind",
                "10,0",
                "--ship-config",
                config,
                "--start",
                "0,0",
                "--end",
                "0,0.5",
                "--start-time",
                "2025-01-01T00:00:00Z",
                "--angle-step",
                "10",
                "--max-isochrones",
                "40",
                "--out",
                self.out,
                "--quiet",
            ]
        )
        self.assertEqual(code, 0)
        with open(self.out, encoding="utf-8") as handle:
            payload = json.load(handle)
        self.assertEqual(payload["propulsion"]["type"], "constant")
        self.assertFalse(payload["propulsion"]["is_sail"])
        self.assertEqual(payload["propulsion"]["max_speed"], 8.0)

    def test_polar_info(self):
        code = main(["polar-info", "--polar", self.polar])
        self.assertEqual(code, 0)

    def test_validate_uniform(self):
        code = main(["validate", "--uniform-wind", "10,0", "--polar", self.polar])
        self.assertEqual(code, 0)


if __name__ == "__main__":
    unittest.main()
