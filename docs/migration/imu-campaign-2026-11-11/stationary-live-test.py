"""Bounded stationary test of the operational local EKF using the PCB gyro."""
import collections
import json
import math
import os
from pathlib import Path
import signal
import statistics
import subprocess
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

out = Path('/tmp/salus-stationary-output')
out.mkdir(exist_ok=True)
rclpy.init()
node = Node('salus_stationary_imu_test')
buffer = Buffer()
listener = TransformListener(buffer, node)
phase = 'baseline'
rows = collections.defaultdict(list)
latest = {}
file = (out / 'samples.jsonl').open('w')
selector = None
watchdog = None
mount = None
original_pid = None
paused = False
error = None


def record(kind, data):
    row = dict(kind=kind, phase=phase, received_monotonic=time.monotonic(), **data)
    latest[kind] = row
    rows[kind].append(row)
    file.write(json.dumps(row, allow_nan=False) + '\n')


def imu(kind, message):
    stamp = message.header.stamp.sec + message.header.stamp.nanosec / 1e9
    record(kind, dict(stamp=stamp, frame=message.header.frame_id,
                      age_s=node.get_clock().now().nanoseconds / 1e9 - stamp,
                      z=message.angular_velocity.z))


def odom(kind, message):
    q = message.pose.pose.orientation
    record(kind, dict(stamp=message.header.stamp.sec + message.header.stamp.nanosec / 1e9,
                      x=message.pose.pose.position.x, y=message.pose.pose.position.y,
                      yaw=math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)),
                      speed=message.twist.twist.linear.x))


subscriptions = [
    node.create_subscription(Imu, '/salus/imu/data', lambda m: imu('selected', m), qos_profile_sensor_data),
    node.create_subscription(Imu, '/hardware/imu_bmi088/data', lambda m: imu('candidate', m), qos_profile_sensor_data),
    node.create_subscription(Imu, '/hardware/imu_primary/data', lambda m: imu('pixhawk', m), qos_profile_sensor_data),
    node.create_subscription(Odometry, '/wheel/odometry', lambda m: odom('wheel', m), qos_profile_sensor_data),
    node.create_subscription(Odometry, '/odometry/local', lambda m: odom('ekf', m), qos_profile_sensor_data),
    node.create_subscription(String, '/hardware/imu_bmi088/status', lambda m: record('status', dict(data=json.loads(m.data))), 10),
]


def spin_for(seconds, require_candidate=False, check_stationary=True):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=.03)
        now = time.monotonic()
        wheel = latest.get('wheel')
        if check_stationary and wheel and abs(wheel['speed']) > .05:
            raise RuntimeError('Wheel speed exceeds stationary-test limit')
        if require_candidate:
            for kind in ('candidate', 'selected', 'ekf', 'wheel'):
                if kind not in latest or now-latest[kind]['received_monotonic'] > 1:
                    raise RuntimeError(f'No fresh {kind} data for 1 s')
            if selector is not None and selector.poll() is not None:
                raise RuntimeError('Temporary selector exited')


def stop(process):
    if process is None:
        return
    try:
        os.killpg(process.pid, signal.SIGINT)
    except ProcessLookupError:
        return
    try:
        process.wait(timeout=3)
    except subprocess.TimeoutExpired:
        pass
    try:
        os.killpg(process.pid, signal.SIGKILL)
    except ProcessLookupError:
        pass
    process.wait(timeout=3)


try:
    spin_for(15)
    for kind in ('selected', 'candidate', 'ekf', 'wheel', 'status'):
        if kind not in latest or time.monotonic()-latest[kind]['received_monotonic'] > .3:
            raise RuntimeError(f'Missing preflight data: {kind}')
    if latest['selected']['frame'] != 'base_link':
        raise RuntimeError('Unexpected original selected frame')
    if not latest['status']['data']['gyro_calibrated']:
        raise RuntimeError('Candidate calibration unavailable')
    if not buffer.can_transform('base_footprint', 'bmi088_link', rclpy.time.Time()):
        mount = subprocess.Popen(['ros2', 'run', 'tf2_ros', 'static_transform_publisher',
                                  '--frame-id', 'base_link', '--child-frame-id', 'bmi088_link'],
                                 stdout=(out/'mount.log').open('w'), stderr=subprocess.STDOUT, start_new_session=True)
        spin_for(2)
    transform = buffer.lookup_transform('base_footprint', 'bmi088_link', rclpy.time.Time())
    (out/'mount.json').write_text(json.dumps(dict(
        rotation=[transform.transform.rotation.x, transform.transform.rotation.y,
                  transform.transform.rotation.z, transform.transform.rotation.w],
        translation=[transform.transform.translation.x, transform.transform.translation.y,
                     transform.transform.translation.z]), indent=2))
    pids = []
    for path in Path('/proc').glob('[0-9]*/cmdline'):
        try:
            args = path.read_bytes().split(b'\0')
        except (FileNotFoundError, ProcessLookupError, PermissionError):
            continue
        if len(args)>1 and args[1].endswith(b'/salus_localization/imu_selector'):
            pids.append(int(path.parent.name))
    if len(pids) != 1:
        raise RuntimeError(f'Expected one original selector process, got {pids}')
    original_pid = pids[0]
    os.kill(original_pid, signal.SIGSTOP)
    paused = True
    phase = 'switching_to_pcb'
    selector = subprocess.Popen([
        'ros2', 'run', 'salus_localization', 'imu_selector', '--ros-args',
        '-r', '__node:=imu_selector_stationary_pcb',
        '-p', 'selected_source:=imu_secondary',
        '-p', 'secondary_topic:=/hardware/imu_bmi088/data',
        '-p', 'secondary_frame:=bmi088_link', '-p', 'output_topic:=/salus/imu/data'],
        stdout=(out/'selector.log').open('w'), stderr=subprocess.STDOUT, start_new_session=True)
    watchdog = subprocess.Popen(['python3', '-c',
        'import os,signal,sys,time; time.sleep(150); '
        'os.killpg(int(sys.argv[1]), signal.SIGKILL); '
        'os.kill(int(sys.argv[2]), signal.SIGCONT)',
        str(selector.pid), str(original_pid)], start_new_session=True)
    spin_for(3)
    if latest['selected']['frame'] != 'bmi088_link':
        raise RuntimeError('Operational IMU topic did not switch to candidate')
    phase = 'pcb_active'
    spin_for(120, require_candidate=True)
except Exception as exception:
    error = str(exception)
finally:
    phase = 'restoring'
    stop(selector)
    if paused:
        os.kill(original_pid, signal.SIGCONT)
    if watchdog is not None:
        watchdog.terminate()
        watchdog.wait(timeout=3)
    phase = 'restored'
    try:
        spin_for(10, check_stationary=False)
        if latest.get('selected', {}).get('frame') != 'base_link':
            raise RuntimeError('Original IMU frame not restored')
    except Exception as exception:
        error = (error + '; ' if error else '') + str(exception)
    stop(mount)
    report = dict(error=error, original_selector_pid=original_pid,
                  original_restored=latest.get('selected', {}).get('frame') == 'base_link', phases={})
    for name in ('baseline', 'pcb_active', 'restored'):
        report['phases'][name] = {}
        for kind in ('selected', 'candidate', 'pixhawk', 'wheel', 'ekf'):
            data = [r for r in rows[kind] if r['phase'] == name]
            if not data:
                continue
            elapsed = data[-1]['received_monotonic']-data[0]['received_monotonic']
            item = dict(count=len(data), received_span_s=elapsed,
                        max_gap_s=max((b['received_monotonic']-a['received_monotonic']
                                       for a,b in zip(data,data[1:])), default=0))
            if kind in ('selected', 'candidate', 'pixhawk'):
                item.update(frames=dict(collections.Counter(r['frame'] for r in data)),
                            gyro_z_mean=statistics.mean(r['z'] for r in data),
                            gyro_z_std=statistics.pstdev(r['z'] for r in data),
                            max_age_s=max(r['age_s'] for r in data),
                            timestamp_regressions=sum(b['stamp']<=a['stamp'] for a,b in zip(data,data[1:])))
            else:
                item.update(position_max_delta_m=max(math.hypot(r['x']-data[0]['x'],r['y']-data[0]['y']) for r in data),
                            yaw_max_delta_deg=max(abs(math.degrees(math.atan2(math.sin(r['yaw']-data[0]['yaw']), math.cos(r['yaw']-data[0]['yaw'])))) for r in data),
                            max_abs_speed=max(abs(r['speed']) for r in data))
            report['phases'][name][kind] = item
    report['last_candidate_status'] = latest.get('status', {}).get('data')
    file.close()
    (out/'summary.json').write_text(json.dumps(report, indent=2, allow_nan=False)+'\n')
    print(json.dumps(report, indent=2, allow_nan=False), flush=True)
    node.destroy_node()
    rclpy.shutdown()
if error:
    raise SystemExit(error)
