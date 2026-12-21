"""Copy a Humble rosbag for EKF replay, allowing wheel odometry to initialize both filters."""
import argparse
from pathlib import Path

import rosbag2_py
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu

WHEEL = '/wheel/odometry'
IMUS = ('/salus/imu/data', '/hardware/imu_bmi088/data')
TOPICS = (WHEEL, *IMUS, '/tf_static')
WHEEL_LEAD_NS = 300_000_000


def stamp(data, message_type):
    header = deserialize_message(data, message_type).header.stamp
    return header.sec * 1_000_000_000 + header.nanosec


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('input', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(args.input), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('', ''))
    topics = {t.name: t for t in reader.get_all_topics_and_types()}
    missing = set(TOPICS) - topics.keys()
    if missing:
        parser.error(f'missing topics: {sorted(missing)}')
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(TOPICS)))
    records = []
    while reader.has_next():
        records.append(reader.read_next())
    wheel = next((row for row in records if row[0] == WHEEL), None)
    if wheel is None:
        parser.error('no wheel measurements')
    start = wheel[2] + WHEEL_LEAD_NS
    wheel_stamp = stamp(wheel[1], Odometry)
    selected = [row for row in records
                if row[0] not in IMUS or
                (row[2] >= start and stamp(row[1], Imu) > wheel_stamp)]
    if any(not any(row[0] == topic for row in selected) for topic in IMUS):
        parser.error('missing IMU measurements after wheel warm-up')
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(args.output), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('', ''))
    for name in TOPICS:
        writer.create_topic(topics[name])
    for topic, data, received in selected:
        writer.write(topic, data, received)
    print(f'Wheel initialization stamp: {wheel_stamp}. Retained {len(selected)} messages.')


if __name__ == '__main__':
    main()
