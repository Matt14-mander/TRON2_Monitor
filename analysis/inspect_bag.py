#!/usr/bin/env python3
"""Report source-time coverage and gaps independently of workstation receive time."""
import argparse
import math
from collections import Counter
from pathlib import Path
from xml.etree import ElementTree

import rosbag2_py
from ament_index_python.packages import get_package_share_directory
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu, JointState
from tf2_msgs.msg import TFMessage


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('bag')
    parser.add_argument('--min-seconds', type=float, default=0.0)
    args = parser.parse_args()
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=args.bag, storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    types = {'/r1/joint_states': JointState, '/r1/imu': Imu}
    counts = Counter()
    samples, last, first, gap, nonmonotonic = Counter(), {}, {}, Counter(), Counter()
    names = set()
    frames = set()
    linked_frames = set()
    invalid = Counter()
    while reader.has_next():
        topic, data, _ = reader.read_next()
        counts[topic] += 1
        if topic in ('/tf', '/tf_static'):
            transforms = deserialize_message(data, TFMessage).transforms
            linked_frames.update(t.child_frame_id for t in transforms)
        if topic not in types:
            continue
        msg = deserialize_message(data, types[topic])
        if isinstance(msg, JointState):
            names.update(msg.name)
            # Leg and arm drivers can publish independent JointState subsets.
            key = (topic, tuple(sorted(msg.name)))
            size = len(msg.name)
            valid = (size > 0 and len(set(msg.name)) == size and len(msg.position) == size
                     and all(len(a) in (0, size) for a in (msg.velocity, msg.effort))
                     and all(math.isfinite(v) for a in (msg.position, msg.velocity, msg.effort) for v in a))
        else:
            key = (topic, ())
            frames.add(msg.header.frame_id)
            valid = all(math.isfinite(v) for vector in (msg.angular_velocity, msg.linear_acceleration)
                        for v in (vector.x, vector.y, vector.z))
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        samples[key] += 1
        invalid[key] += int(not valid or stamp <= 0)
        first.setdefault(key, stamp)
        if key in last:
            delta = stamp - last[key]
            nonmonotonic[key] += int(delta <= 0)
            gap[key] = max(gap[key], delta)
        last[key] = stamp
    ok = all(counts[t] > 0 for t in types)
    for key, count in samples.items():
        duration = (last[key] - first[key]) * 1e-9
        rate = (count - 1) / duration if duration > 0 else 0
        topic, joints = key
        print(f'{topic} {",".join(joints)}: n={count}, span={duration:.3f}s, rate={rate:.2f}Hz, '
              f'max_gap={gap[key]/1e6:.2f}ms, nonmonotonic={nonmonotonic[key]}, invalid={invalid[key]}')
        ok &= duration > 0 and duration >= args.min_seconds and not nonmonotonic[key] and not invalid[key]
    for topic in ('/tf', '/tf_static', '/r1/robot_description'):
        print(f'{topic}: n={counts[topic]}')
        ok &= counts[topic] > 0
    urdf = Path(get_package_share_directory('tron2_monitor')) / 'tron2a/SFYG_TRON2A/urdf/robot.urdf'
    model_joints = ElementTree.parse(urdf).findall('joint')
    expected = {j.get('name') for j in model_joints if j.get('type') != 'fixed'}
    expected_tf = {'r1/' + j.find('child').get('link') for j in model_joints
                   if j.get('type') == 'fixed' or j.get('name') in names}
    print('Missing TF child frames:', sorted(expected_tf - linked_frames))
    print('Absent model joints:', sorted(expected - names), 'Unexpected names:', sorted(names - expected))
    print('IMU frames:', sorted(frames))
    required = {n for n in expected if not n.startswith('gripper')}
    ok &= required <= names <= expected and frames == {'r1/base_imu'} and expected_tf <= linked_frames
    raise SystemExit(0 if ok else 1)


if __name__ == '__main__':
    main()
