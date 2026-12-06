"""线段相交与 GeoJSON 障碍测试。"""

import json
import os
import tempfile
import unittest

from qtvlm_router.obstacles import SegmentSet, load_geojson_obstacles


class ObstacleTest(unittest.TestCase):
    """障碍物测试。"""

    def test_segment_crossing(self):
        """测试线段相交。"""
        barrier = SegmentSet([((0.5, -1.0), (0.5, 1.0))])
        self.assertTrue(barrier.crosses(0.0, 0.0, 1.0, 0.0))
        self.assertFalse(barrier.crosses(0.0, 0.0, 0.4, 0.0))
        self.assertFalse(barrier.crosses(0.0, 2.0, 1.0, 2.0))

    def test_geojson_loader(self):
        """测试 GeoJSON 加载。"""
        feature = {
            "type": "Feature",
            "geometry": {
                "type": "LineString",
                "coordinates": [[0.5, -1.0], [0.5, 1.0]],
            },
            "properties": {},
        }
        handle = tempfile.NamedTemporaryFile("w", suffix=".geojson", delete=False)
        json.dump(feature, handle)
        handle.close()
        try:
            barrier = load_geojson_obstacles(handle.name)
            self.assertTrue(barrier.crosses(0.0, 0.0, 1.0, 0.0))  # 测试线段相交。
        finally:
            os.unlink(handle.name)


if __name__ == "__main__":
    unittest.main()
