import unittest

from imu_fusion_core import ImuSample, fuse


def sample(gz=0.0, az=9.81, received=10.0, stamp=1):
    return ImuSample((0.0, 0.0, gz), (0.0, 0.0, az), received, stamp)


class FusionTests(unittest.TestCase):
    def setUp(self):
        self.enabled = {1: True, 2: True, 3: True}
        self.samples = {1: sample(0.01), 2: sample(-0.01), 3: sample(0.0)}

    def test_all_three_average(self):
        result = fuse(self.samples, self.enabled, 10.1)
        self.assertEqual(result.accepted, (1, 2, 3))
        self.assertAlmostEqual(result.gyro[2], 0.0)
        self.assertEqual(result.state, "healthy")
        self.assertFalse(result.safe_action_required)

    def test_outlier_is_rejected(self):
        self.samples[3] = sample(2.0)
        result = fuse(self.samples, self.enabled, 10.1)
        self.assertEqual(result.accepted, (1, 2))
        self.assertEqual(result.status[3], "outlier_or_disagreement")

    def test_dead_sensor_fails_over_to_two(self):
        self.samples[3] = sample(received=9.0)
        result = fuse(self.samples, self.enabled, 10.1)
        self.assertEqual(result.accepted, (1, 2))
        self.assertEqual(result.status[3], "stale")

    def test_manual_disable_and_single_degraded(self):
        self.enabled[3] = False
        self.assertEqual(fuse(self.samples, self.enabled, 10.1).accepted, (1, 2))
        self.enabled[2] = False
        result = fuse(self.samples, self.enabled, 10.1)
        self.assertEqual(result.state, "degraded")
        self.assertTrue(result.safe_action_required)

    def test_two_disagree_is_fault(self):
        self.enabled[3] = False
        self.samples[2] = sample(2.0)
        result = fuse(self.samples, self.enabled, 10.1)
        self.assertEqual(result.state, "fault")
        self.assertIsNone(result.gyro)

    def test_no_valid_sensor_is_fault(self):
        result = fuse({}, self.enabled, 10.1)
        self.assertEqual(result.state, "fault")
        self.assertTrue(result.safe_action_required)

    def test_old_timestamp_is_not_averaged_with_current_motion(self):
        self.samples[1] = sample(stamp=1_000_000_000)
        self.samples[2] = sample(stamp=1_000_000_000)
        self.samples[3] = sample(stamp=1_200_000_000)
        result = fuse(self.samples, self.enabled, 10.1)
        self.assertEqual(result.accepted, (3,))
        self.assertEqual(result.status[1], "unsynchronized")


if __name__ == "__main__":
    unittest.main()
