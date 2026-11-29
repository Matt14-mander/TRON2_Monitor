"""Regression checks for LimX timestamps, joint calibration and quaternion order."""
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from source_node import Source


class SdkFieldsTest(unittest.TestCase):
    def setUp(self):
        self.node = Mock()
        self.node.names = ['knee_L_Joint', 'arm1_Joint']
        self.node.mapping = None
        self.node.stamp = Source.stamp
        self.node.forward_joints.side_effect = lambda msg: Source.forward_joints(self.node, msg)
        self.state = SimpleNamespace(q=[0.25], dq=[3.0], tau=[2.0], stamp=1_234_000_789)

    def test_calibrated_position_and_effort(self):
        self.node.mapping = [{'name': 'arm1_Joint', 'sign': -1, 'offset': 0.75}]
        Source.on_joints(self.node, self.state)
        msg = self.node.joints.publish.call_args.args[0]
        self.assertEqual(msg.name, ['arm1_Joint'])
        self.assertEqual((msg.position[0], msg.velocity[0], msg.effort[0]), (0.5, -3, -2))
        self.assertEqual((msg.header.stamp.sec, msg.header.stamp.nanosec), (1, 234000789))

    def test_unnamed_input_needs_mapping(self):
        Source.on_joints(self.node, self.state)
        self.node.joints.publish.assert_not_called()

    def test_named_feedback_allows_missing_optional_arrays(self):
        self.state.motor_names = ['knee_L_Joint']
        self.state.dq, self.state.tau = [], []
        Source.on_joints(self.node, self.state)
        msg = self.node.joints.publish.call_args.args[0]
        self.assertEqual(msg.name, self.state.motor_names)
        self.assertEqual(list(msg.effort), [])

    def test_invalid_feedback_is_filtered(self):
        self.state.motor_names = ['arm1_Joint']
        self.state.q = [float('nan')]
        Source.on_joints(self.node, self.state)
        self.node.joints.publish.assert_not_called()

    def test_scalar_first_quaternion_and_unknown_orientation(self):
        imu = SimpleNamespace(stamp=self.state.stamp, quat=[0.5, -0.5, 0.5, -0.5],
                              gyro=[0, 1, 2], acc=[0, 0, 9.81])
        Source.on_imu(self.node, imu)
        msg = self.node.imu.publish.call_args.args[0]
        self.assertEqual((msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w),
                         (-0.5, 0.5, -0.5, 0.5))
        self.assertEqual(msg.angular_velocity.y, 1.0)
        self.assertEqual(msg.header.frame_id, 'r1/base_imu')
        imu.quat = [0] * 4
        Source.on_imu(self.node, imu)
        self.assertEqual(self.node.imu.publish.call_args.args[0].orientation_covariance[0], -1)


if __name__ == '__main__':
    unittest.main()
