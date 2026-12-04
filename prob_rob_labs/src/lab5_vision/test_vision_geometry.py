import math
import unittest

from vision_geometry import (landmark_pixels, project_landmark,
                             true_measurement, wrapped_angle)


class GeometryTests(unittest.TestCase):
    def test_sample_corners_from_live_cyan_topic(self):
        points = [(283,281),(356,281),(284,93),(356,92),
                  (330,284),(312,284),(293,88),(344,87),
                  (331,85),(311,85),(283,230)]
        blob = landmark_pixels(points, 640, 480, 530.47, 530.47,
                               240, .5, .103)
        self.assertIsNotNone(blob)
        self.assertEqual(blob.height, 199)
        self.assertEqual(blob.center_x, 319.5)
        measured = project_landmark(blob, 530.47, 530.47, 320, .5)
        self.assertAlmostEqual(measured.distance_m, 1.33284, places=4)
        self.assertGreater(measured.bearing_rad, 0)

    def test_rejects_partial_edge_and_missing_landmark(self):
        self.assertIsNone(landmark_pixels([], 640, 480, 530, 530))
        self.assertIsNone(landmark_pixels([(0,40),(5,40),(0,80),(5,80)],
                                          640,480,530,530))
        # A near camera view can lose its top while retaining a plausible
        # width/height aspect, so compare the y extrema to the camera horizon.
        partial = [(280,140),(390,140),(280,362),(390,362)]
        self.assertIsNone(landmark_pixels(partial,640,480,530,530,
                                          240,.5,.103))
        isolated_top = [(249,21),(250,343),(280,351),(310,355),
                        (360,357),(440,360)]
        self.assertIsNone(landmark_pixels(isolated_top,640,480,530,530,
                                          240,.5,.103))

    def test_camera_offset_and_bearing_sign(self):
        # Camera optical axes: +x right, +z forward, mounted 0.076 m ahead.
        q = (-.5,.5,-.5,.5)
        result = true_measurement((-1.5,0,0),(0,0,0,1),
                                  (.076,0,.103),q,(0,0,.25))
        self.assertIsNotNone(result)
        self.assertAlmostEqual(result[0], 1.424, places=2)
        self.assertAlmostEqual(result[1], 0, places=2)
        left = true_measurement((-1.5,0,0),(0,0,0,1),
                                (.076,0,.103),q,(0,.3,.25))
        self.assertGreater(left[1], 0)

    def test_wrap(self):
        self.assertAlmostEqual(wrapped_angle(math.pi+.1), -math.pi+.1)


if __name__ == '__main__':
    unittest.main()
