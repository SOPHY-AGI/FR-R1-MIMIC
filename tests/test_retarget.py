import unittest
import numpy as np
from fr_r1 import NAMES, standing, validate_positions
from main_mimic_demo import retarget


class RetargetTests(unittest.TestCase):
    def test_missing_observation_returns_standing(self):
        self.assertEqual(retarget(None), standing())

    def test_synthetic_front_is_bounded(self):
        pts = [[0.5, 0.5, 0.0, 0.0] for _ in range(17)]
        for i, x, y in [(5,.65,.3),(7,.8,.4),(9,.9,.5),(6,.35,.3),
                         (8,.2,.4),(10,.1,.5),(11,.6,.6),(12,.4,.6),
                         (13,.6,.75),(14,.4,.75),(15,.6,.9),(16,.4,.9)]:
            pts[i] = [x,y,0.0,1.0]
        pose = retarget({"landmarks":pts,"image_size":[640,480]})
        self.assertEqual(set(pose), set(NAMES))
        validate_positions(pose)
        self.assertTrue(np.isfinite(list(pose.values())).all())
        self.assertEqual(pose["l_wrist_roll_joint"], standing()["l_wrist_roll_joint"])


if __name__ == "__main__":
    unittest.main()
