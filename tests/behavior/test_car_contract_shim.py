"""Pure parts of the Gym shim (S9): car caps and the pose-fault window."""
import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'tools' / 'behavior'))
from car_contract_shim import clamp_drive, pose_published  # noqa: E402


class Shim(unittest.TestCase):
    def test_caps(self):
        self.assertEqual(clamp_drive(1.0, 0.5, 0.7, 0.349, 0.315), (0.7, 0.349))
        self.assertEqual(clamp_drive(0.3, -0.5, 0.7, 0.349, 0.315), (0.3, -0.315))
        self.assertEqual(clamp_drive(-0.2, 0.0, 0.7, 0.349, 0.315), (0.0, 0.0))        # no reverse
        self.assertEqual(clamp_drive(math.nan, 0.1, 0.7, 0.349, 0.315), (0.0, 0.0))
        self.assertEqual(clamp_drive(0.3, math.inf, 0.7, 0.349, 0.315), (0.0, 0.0))

    def test_fault_window(self):
        self.assertTrue(pose_published(None, 20.0, 6.0))       # not moving yet
        self.assertTrue(pose_published(19.9, 20.0, 6.0))
        self.assertFalse(pose_published(20.0, 20.0, 6.0))
        self.assertFalse(pose_published(25.9, 20.0, 6.0))
        self.assertTrue(pose_published(26.0, 20.0, 6.0))
        self.assertTrue(pose_published(22.0, -1.0, 6.0))       # off


if __name__ == '__main__':
    unittest.main()
