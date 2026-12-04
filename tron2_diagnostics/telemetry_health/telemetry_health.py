#!/usr/bin/env python3
"""Monitor standard SFYG feedback independently of the source or controller."""
import math
import time
from collections import deque
from functools import partial

import rclpy
from diagnostic_msgs.msg import DiagnosticStatus
from diagnostic_updater import Updater
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState


class Channel:
    def __init__(self):
        self.arrivals = deque(maxlen=32)
        self.last_stamp = None
        self.repeats = 0
        self.rewinds = 0
        self.invalid = 0
        self.fault = ''

    def observe(self, now, stamp, valid):
        if not valid or stamp <= 0:
            self.invalid += 1
            self.fault = 'invalid sample'
            return
        previous = self.last_stamp
        self.last_stamp = stamp
        if previous is not None and stamp <= previous:
            self.repeats += int(stamp == previous)
            self.rewinds += int(stamp < previous)
            self.fault = 'source stamp did not advance'
            return
        self.arrivals.append(now)
        self.fault = ''

    def hz(self):
        if len(self.arrivals) < 2:
            return None
        span = self.arrivals[-1] - self.arrivals[0]
        return (len(self.arrivals) - 1) / span if span > 0 else None


class Group:
    def __init__(self, members, timeout, minimum_hz, required):
        if (not members or len(set(members)) != len(members)
                or not math.isfinite(timeout) or timeout <= 0
                or not math.isfinite(minimum_hz) or minimum_hz < 0):
            raise ValueError('Check telemetry members, timeout and minimum frequency')
        self.channels = {name: Channel() for name in members}
        self.timeout = timeout
        self.minimum_hz = minimum_hz
        self.required = required

    def report(self, stat, now):
        missing, stale, faulty, slow = [], [], [], []
        ages, rates = [], []
        for name, channel in self.channels.items():
            if channel.fault:
                faulty.append(f'{name}: {channel.fault}')
            if not channel.arrivals:
                missing.append(name)
                continue
            age = now - channel.arrivals[-1]
            ages.append(age)
            if age >= self.timeout:
                stale.append(name)
                rates.append(0.0)
            else:
                hz = channel.hz()
                if hz is not None:
                    rates.append(hz)
                    if hz < self.minimum_hz:
                        slow.append(name)
        if len(missing) == len(self.channels) and not self.required and not faulty:
            stat.summary(DiagnosticStatus.OK, 'Optional feedback unavailable')
        elif missing or stale:
            stat.summary(DiagnosticStatus.STALE if self.required else DiagnosticStatus.WARN,
                         'Feedback missing or stale')
        elif faulty or slow:
            stat.summary(DiagnosticStatus.WARN, 'Invalid, nonmonotonic or slow feedback')
        else:
            stat.summary(DiagnosticStatus.OK, 'Receiving feedback')
        stat.add('missing', ', '.join(missing))
        stat.add('stale', ', '.join(stale))
        stat.add('faults', ', '.join(faulty))
        stat.add('slow', ', '.join(slow))
        stat.add('oldest_valid_age_s', f'{max(ages):.3f}' if ages else 'unknown')
        stat.add('min_valid_receive_hz', f'{min(rates):.2f}' if rates else 'unknown')
        for key in ('repeats', 'rewinds', 'invalid'):
            stat.add(key, str(sum(getattr(c, key) for c in self.channels.values())))
        return stat


def source_ns(msg):
    stamp = msg.header.stamp
    return stamp.sec * 10**9 + stamp.nanosec


class HealthNode(Node):
    def __init__(self):
        super().__init__('telemetry_health')
        self.updater = Updater(self, period=0.2)
        self.updater.setHardwareID('r1/SFYG_TRON2A')
        self.joints = {}
        for name in ('left_leg', 'right_leg', 'arm', 'gripper', 'imu'):
            members = self.declare_parameter(name + '.members', ['imu'] if name == 'imu' else ['']).value
            if '' in members:
                raise ValueError(f'Missing members for {name}')
            group = Group(members, self.declare_parameter(name + '.timeout_s', 1.0).value,
                          self.declare_parameter(name + '.minimum_hz', 0.0).value,
                          self.declare_parameter(name + '.required', name != 'gripper').value)
            if name == 'imu':
                if members != ['imu']:
                    raise ValueError('IMU expects one channel named imu')
                self.imu = group.channels['imu']
            else:
                if self.joints.keys() & group.channels.keys():
                    raise ValueError('A joint belongs to more than one group')
                self.joints.update(group.channels)
            self.updater.add('r1/' + name, partial(self.report, group))
        self.create_subscription(JointState, 'joint_states', self.on_joints, qos_profile_sensor_data)
        self.create_subscription(Imu, 'imu', self.on_imu, qos_profile_sensor_data)

    @staticmethod
    def report(group, stat):
        return group.report(stat, time.monotonic())

    def on_joints(self, msg):
        now, stamp = time.monotonic(), source_ns(msg)
        size = len(msg.name)
        layout_ok = (len(msg.position) == size and len(set(msg.name)) == size
                     and all(len(a) in (0, size) for a in (msg.velocity, msg.effort)))
        for i, name in enumerate(msg.name):
            if name in self.joints:
                valid = layout_ok and all(math.isfinite(a[i]) for a in
                                          (msg.position, msg.velocity, msg.effort) if len(a))
                self.joints[name].observe(now, stamp, valid)

    def on_imu(self, msg):
        valid = (msg.header.frame_id == 'r1/base_imu' and
                 all(math.isfinite(v) for vec in (msg.angular_velocity, msg.linear_acceleration)
                     for v in (vec.x, vec.y, vec.z)))
        self.imu.observe(time.monotonic(), source_ns(msg), valid)


def main():
    rclpy.init()
    node = HealthNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
