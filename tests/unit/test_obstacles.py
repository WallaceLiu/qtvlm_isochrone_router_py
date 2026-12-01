"""线段相交与 GeoJSON 障碍测试。"""

import json
import os
import tempfile
import unittest

from qtvlm_router.obstacles import SegmentSet, load_geojson_obstacles


class ObstacleTest(unittest.TestCase):
    def test_segment_crossing(self):
        barrier = SegmentSet([((0.5, -1.0), (0.5, 1.0))])
        self.assertTrue(barrier.crosses(0.0, 0.0, 1.0, 0.0))
        self.assertFalse(barrier.crosses(0.0, 0.0, 0.4, 0.0))
        self.assertFalse(barrier.crosses(0.0, 2.0, 1.0, 2.0))

    def test_geojson_loader(self):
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
            self.assertTrue(barrier.crosses(0.0, 0.0, 1.0, 0.0))
        finally:
            os.unlink(handle.name)


if __name__ == "__main__":
    unittest.main()
