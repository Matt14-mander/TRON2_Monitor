from pathlib import Path
import sys

from diagnostic_msgs.msg import DiagnosticStatus
from diagnostic_updater import DiagnosticStatusWrapper

sys.path.insert(0, str(Path(__file__).resolve().parent))
from telemetry_health import Group


def snapshot(group, now):
    status = group.report(DiagnosticStatusWrapper(), now)
    return status.level, {item.key: item.value for item in status.values}


def test_partial_group_stops_and_recovers():
    group = Group(['elbow', 'wrist'], 1.0, 0.0, True)
    assert snapshot(group, 0)[0] == DiagnosticStatus.STALE
    for ch in group.channels.values():
        ch.observe(0, 100, True)
    group.channels['elbow'].observe(1.1, 200, True)
    level, fields = snapshot(group, 1.1)
    assert level == DiagnosticStatus.STALE and fields['stale'] == 'wrist'
    group.channels['wrist'].observe(1.2, 300, True)
    assert snapshot(group, 1.2)[0] == DiagnosticStatus.OK


def test_duplicate_rewind_and_invalid_do_not_refresh_valid_age():
    group = Group(['imu'], 1.0, 0.0, True)
    channel = group.channels['imu']
    for now, stamp, valid in [(0, 50, True), (.1, 50, True), (.2, 1, True), (.3, 2, False)]:
        channel.observe(now, stamp, valid)
    level, fields = snapshot(group, .4)
    assert level == DiagnosticStatus.WARN
    assert [fields[k] for k in ('repeats', 'rewinds', 'invalid')] == ['1', '1', '1']
    assert fields['oldest_valid_age_s'] == '0.400'
    assert snapshot(group, 1.1)[0] == DiagnosticStatus.STALE
    channel.observe(1.2, 2, True)
    assert snapshot(group, 1.2)[0] == DiagnosticStatus.OK


def test_frequency_uses_arrival_clock_and_optional_gripper():
    group = Group(['finger'], 2.0, 5.0, False)
    assert snapshot(group, 0)[0] == DiagnosticStatus.OK
    group.channels['finger'].observe(0.0, 1, True)
    group.channels['finger'].observe(1.0, 2, True)
    level, fields = snapshot(group, 1.1)
    assert level == DiagnosticStatus.WARN and fields['min_valid_receive_hz'] == '1.00'
    assert snapshot(group, 3.1)[0] == DiagnosticStatus.WARN
