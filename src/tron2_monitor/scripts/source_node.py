#!/usr/bin/env python3
"""Read-only SDK adapter and deterministic SFYG telemetry fixture."""
import json
import hashlib
import math
import time
from pathlib import Path
from xml.etree import ElementTree

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import String


class Source(Node):
    def __init__(self):
        super().__init__('telemetry_source')
        model = Path(get_package_share_directory('tron2_monitor')) / 'tron2a/SFYG_TRON2A/urdf/robot.urdf'
        self.names = [j.get('name') for j in ElementTree.parse(model).findall('joint')
                      if j.get('type') in ('revolute', 'prismatic', 'continuous')]
        mode = self.declare_parameter('source', 'demo').value
        arm = self.declare_parameter('arm_topic', '').value
        if mode != 'bridge':
            self.joints = self.create_publisher(JointState, 'joint_states', 50)
            self.imu = self.create_publisher(Imu, 'imu', 50)
        if mode == 'demo':
            self.start = time.monotonic()
            self.create_timer(0.02, self.demo)
        elif mode == 'sdk':
            self.start_sdk()
        elif mode == 'bridge':
            self.start_bridge()
        else:
            raise ValueError(f'Unknown telemetry source {mode}')

        if arm and mode in ('sdk', 'bridge'):
            if mode == 'bridge' and not hasattr(self, 'joints'):
                self.joints = self.create_publisher(JointState, 'joint_states', 50)
            self.subscribe_joints(arm)
        meta = self.create_publisher(String, 'run_info', QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        info = {'model': 'SFYG_TRON2A', 'urdf_sha256': hashlib.sha256(model.read_bytes()).hexdigest(),
                'source': mode, 'arm_topic': arm, 'notes': self.declare_parameter('notes', '').value}
        if mode == 'sdk':
            info['sdk_index_mapping'] = self.mapping
        elif mode == 'bridge':
            info.update({k: self.get_parameter(k).value for k in ('joint_topic', 'imu_topic')})
        meta.publish(String(data=json.dumps(info, ensure_ascii=False)))

    def subscribe_joints(self, topic):
        if self.resolve_topic_name(topic) == self.joints.topic_name:
            raise ValueError('Joint input and output resolve to the same topic')
        self.create_subscription(JointState, topic, self.forward_joints, qos_profile_sensor_data)

    def forward_joints(self, msg):
        n = len(msg.name)
        if (not n or len(msg.position) != n or len(set(msg.name)) != n or set(msg.name) - set(self.names)
                or any(len(v) not in (0, n) for v in (msg.velocity, msg.effort))
                or any(not math.isfinite(v) for a in (msg.position, msg.velocity, msg.effort) for v in a)):
            self.get_logger().error('Invalid SFYG JointState fields', throttle_duration_sec=5)
            return
        self.joints.publish(msg)

    def start_bridge(self):
        joint_topic = self.declare_parameter('joint_topic', '/joint_states').value
        imu_topic = self.declare_parameter('imu_topic', '/imu/data').value
        # A driver may already publish one or both canonical topics directly.
        if self.resolve_topic_name(joint_topic) != self.resolve_topic_name('joint_states'):
            self.joints = self.create_publisher(JointState, 'joint_states', 50)
            self.subscribe_joints(joint_topic)
        if self.resolve_topic_name(imu_topic) != self.resolve_topic_name('imu'):
            self.imu = self.create_publisher(Imu, 'imu', 50)
            self.create_subscription(Imu, imu_topic, self.forward_imu, qos_profile_sensor_data)

    def forward_imu(self, msg):
        if msg.header.frame_id not in ('base_imu', 'r1/base_imu'):
            self.get_logger().error(f'Unmapped IMU frame {msg.header.frame_id!r}', throttle_duration_sec=5)
            return
        msg.header.frame_id = 'r1/base_imu'
        self.imu.publish(msg)

    def start_sdk(self):
        import limxsdk.robot.Robot as Robot
        import limxsdk.robot.RobotType as RobotType

        ip = self.declare_parameter('robot_ip', '').value
        path = self.declare_parameter('mapping', '').value
        if not ip:
            raise ValueError('Set robot_ip to the SFYG robot address')
        self.mapping = json.loads(Path(path).read_text()) if path else None
        if self.mapping is not None:
            names = [row['name'] for row in self.mapping]
            if not names or len(set(names)) != len(names) or set(names) - set(self.names):
                raise ValueError('Mapping must contain unique SFYG URDF names in SDK index order')
            for row in self.mapping:
                if row.get('sign', 1) not in (-1, 1) or not math.isfinite(row.get('offset', 0)):
                    raise ValueError(f'Invalid calibration for {row["name"]}')
        self.robot = Robot(RobotType.Tron2)
        if not self.robot.init(ip):
            raise RuntimeError(f'LimX SDK initialization failed for {ip}')
        for subscribe, callback in [(self.robot.subscribeRobotState, self.on_joints),
                                    (self.robot.subscribeImuData, self.on_imu)]:
            if subscribe(callback) is False:
                raise RuntimeError(f'Subscription failed for {callback.__name__}')

    @staticmethod
    def stamp(message, ns):
        sec, nsec = divmod(int(ns), 10**9)
        message.header.stamp.sec = sec
        message.header.stamp.nanosec = nsec

    def on_joints(self, sample):
        try:
            q, dq, tau = map(list, (sample.q, sample.dq, sample.tau))
            rows = self.mapping
            if rows is None:
                rows = [{'name': n} for n in getattr(sample, 'motor_names', ())]
            names = [r['name'] for r in rows]
            if (not names or len(names) != len(q) or len(set(names)) != len(names)
                    or set(names) - set(self.names) or any(len(v) not in (0, len(q)) for v in (dq, tau))):
                raise ValueError(f'Check mapping against {len(q)} SDK channels; '
                                 f'reported names={list(getattr(sample, "motor_names", ()) or ())}, '
                                 f'raw q={q}, stamp={sample.stamp}')
            msg = JointState()
            self.stamp(msg, sample.stamp)
            msg.name = names
            msg.position = [float(v * r.get('sign', 1) + r.get('offset', 0)) for v, r in zip(q, rows)]
            msg.velocity = [float(v * r.get('sign', 1)) for v, r in zip(dq, rows)]
            msg.effort = [float(v * r.get('sign', 1)) for v, r in zip(tau, rows)]
            self.forward_joints(msg)
        except (ValueError, AttributeError, OverflowError, TypeError, AssertionError) as exc:
            self.get_logger().error(str(exc), throttle_duration_sec=5)

    def on_imu(self, sample):
        try:
            msg = Imu()
            self.stamp(msg, sample.stamp)
            msg.header.frame_id = 'r1/base_imu'
            w, x, y, z = map(float, sample.quat)
            if all(math.isfinite(v) for v in (w, x, y, z)) and abs(w*w+x*x+y*y+z*z-1) < 0.02:
                msg.orientation.w, msg.orientation.x = w, x
                msg.orientation.y, msg.orientation.z = y, z
            else:
                msg.orientation_covariance[0] = -1.0
            for vec, values in [(msg.angular_velocity, sample.gyro), (msg.linear_acceleration, sample.acc)]:
                vec.x, vec.y, vec.z = map(float, values)
            self.imu.publish(msg)
        except (ValueError, AttributeError, OverflowError, TypeError, AssertionError) as exc:
            self.get_logger().error(str(exc), throttle_duration_sec=5)

    def demo(self):
        t = time.monotonic() - self.start
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.names
        msg.position = [0.12 * math.sin(t) if n in ('arm1_Joint', 'knee_L_Joint') else 0.0
                        for n in self.names]
        self.joints.publish(msg)
        imu = Imu()
        imu.header.stamp = msg.header.stamp
        imu.header.frame_id = 'r1/base_imu'
        imu.orientation.w = 1.0
        imu.linear_acceleration.z = 9.80665
        self.imu.publish(imu)


def main():
    rclpy.init()
    node = Source()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
