import math
import unittest

from fr_r1 import (COMMIT, JOINTS, NAMES, link_points, packet, standing,
                   validate_packet, validate_positions, zero)


class CanonTests(unittest.TestCase):
    def test_topology_and_order(self):
        self.assertEqual(len(NAMES), 27)
        self.assertEqual(len(set(NAMES)), 27)
        self.assertEqual(NAMES[12:15], ("waist_yaw_joint", "chest_roll_joint",
                                        "chest_pitch_joint"))
        self.assertEqual(NAMES[25:], ("head_yaw_joint", "head_pitch_joint"))
        self.assertEqual(NAMES[17], "l_upper_arm_yaw_joint")
        self.assertEqual(NAMES[24], "r_wrist_roll_joint")
        self.assertTrue(all(j["manufacturer_bus_id"] is None for j in JOINTS))

    def test_pose_roundtrip(self):
        for pose in (standing(), zero()):
            p = packet(pose)
            self.assertEqual(validate_packet(p), p)
            self.assertEqual(p["reference_commit"], COMMIT)
            self.assertEqual(len(link_points(pose)), 28)

    def test_reject_wrong_model_and_hardware_mode(self):
        for field, value in (("model", "prototype"), ("mode", "hardware"),
                             ("reference_commit", "latest"), ("units", "tick")):
            p = packet(standing())
            p[field] = value
            with self.assertRaises(ValueError):
                validate_packet(p)

    def test_reject_bad_values(self):
        for value in (float("nan"), float("inf"), True, 100, "0"):
            pose = standing()
            pose[NAMES[0]] = value
            with self.assertRaises(ValueError):
                validate_positions(pose)
        pose = standing()
        pose["legacy_servo_1"] = 0
        with self.assertRaises(ValueError):
            validate_positions(pose)

    def test_zero_pose_symmetry(self):
        points = link_points(zero())
        for joint in JOINTS[:6]:
            left = joint["child_link"]
            right = "r_" + left[2:]
            a, b = points[left], points[right]
            self.assertAlmostEqual(a[0], b[0])
            self.assertAlmostEqual(a[1], -b[1])
            self.assertAlmostEqual(a[2], b[2])

    def test_joint_rotation_moves_descendants(self):
        before = link_points(zero())
        pose = zero()
        pose["l_shoulder_roll_joint"] = -0.5
        after = link_points(pose)
        self.assertNotEqual(before["l_wrist_roll_link"], after["l_wrist_roll_link"])
        self.assertEqual(before["r_wrist_roll_link"], after["r_wrist_roll_link"])
        self.assertTrue(all(math.isfinite(v) for p in after.values() for v in p))


if __name__ == "__main__":
    unittest.main()
