#!/usr/bin/env python3
import argparse
import json
import os
import numpy as np
import rosbag
from rospy.rostime import Time
from sensor_msgs.msg import PointField

NS = 1_000_000_000


def ros_time(ns):
    return Time(*divmod(int(ns), NS))


def point_records(msg):
    fields = [f for f in msg.fields if f.name == 'time']
    if len(fields) != 1 or fields[0].count != 1:
        raise ValueError('Expected a scalar PointCloud2 time field')
    field = fields[0]
    types = {PointField.FLOAT32: 'f4', PointField.FLOAT64: 'f8'}
    if field.datatype not in types:
        raise ValueError('Expected FLOAT32 or FLOAT64 time in seconds')
    dtype = np.dtype(('>' if msg.is_bigendian else '<') + types[field.datatype])
    if field.offset + dtype.itemsize > msg.point_step or msg.width * msg.height == 0:
        raise ValueError('Invalid or empty PointCloud2 layout')
    # Copy whole raw records, including padding and all unknown fields.
    records = np.ndarray((msg.height, msg.width), dtype=f'V{msg.point_step}',
                         buffer=bytes(msg.data), strides=(msg.row_step, msg.point_step)).copy().reshape(-1)
    times = np.ndarray(records.shape, dtype=dtype, buffer=records,
                       offset=field.offset, strides=(msg.point_step,))
    return records, times, field.offset, dtype


def scan_range(msg):
    _, times, _, _ = point_records(msg)
    lo, hi = float(np.min(times)), float(np.max(times))
    if not np.isfinite(lo) or not np.isfinite(hi) or hi <= lo or max(abs(lo), abs(hi)) > 1.0:
        raise ValueError(f'Invalid relative time range: {lo}, {hi}; expected seconds')
    header = msg.header.stamp.to_nsec()
    return header + round(lo * NS), header + round(hi * NS), lo, hi


def reverse_cloud(msg, C, end_ns, method='pointwise'):
    records, times, offset, dtype = point_records(msg)
    if method == 'pointwise':
        relative = float(np.max(times)) - times.astype(np.float64)
        order = np.argsort(relative, kind='stable')
    else:
        # Preserve internal acquisition order; move the entire scan interval.
        relative = times.astype(np.float64) - float(np.min(times))
        order = np.arange(len(records))
    records = records[order].copy()
    new_times = np.ndarray(records.shape, dtype=dtype, buffer=records,
                           offset=offset, strides=(msg.point_step,))
    new_times[:] = relative[order]
    msg.header.stamp = ros_time(C - end_ns)
    msg.height, msg.width = 1, len(records)
    msg.row_step = msg.width * msg.point_step
    msg.data = records.tobytes()
    return msg


def inspect(args):
    i = -1
    with rosbag.Bag(args.input, 'r') as bag:
        for i, (_, msg, _) in enumerate(bag.read_messages(topics=[args.lidar_topic])):
            start, end, lo, hi = scan_range(msg)
            _, times, _, _ = point_records(msg)
            if i == 0:
                print('Fields:', [(f.name, f.datatype, f.offset) for f in msg.fields])
            print(f'Scan {i}: header={msg.header.stamp.to_sec():.9f}, '
                  f'min={lo:.9f}s, max={hi:.9f}s, span={(end-start)/1e6:.3f}ms, '
                  f'points={len(times)}, unique_times={len(np.unique(times))}')
            if i + 1 >= args.inspect:
                return
    if i < 0:
        raise ValueError('No point clouds')


def generate(args):
    if not args.output:
        raise ValueError('--output is required for generation')
    if os.path.realpath(args.input) == os.path.realpath(args.output) or os.path.exists(args.output):
        raise ValueError('Output already exists or matches input; choose a new path')
    metadata_path = args.output + '.json'
    if os.path.exists(metadata_path):
        raise ValueError('Output metadata already exists; choose a new path')
    if not np.isfinite(args.boundary_gap) or args.boundary_gap < 1e-6:
        raise ValueError('--boundary-gap must be at least 1 microsecond')
    gap_ns = round(args.boundary_gap * NS)

    clouds, imus = [], []
    bag_end_ns = None
    with rosbag.Bag(args.input, 'r') as bag:
        for topic, msg, bag_time in bag.read_messages(topics=[args.lidar_topic, args.imu_topic]):
            t_ns = bag_time.to_nsec()
            bag_end_ns = t_ns if bag_end_ns is None else max(bag_end_ns, t_ns)
            if topic == args.lidar_topic:
                start, end, _, _ = scan_range(msg)
                clouds.append((start, end, msg))
            else:
                imus.append((msg.header.stamp.to_nsec(), msg))
    if not clouds or len(imus) < 2:
        raise ValueError('Missing LiDAR or IMU data')
    imu_start = min(t for t, _ in imus)
    imu_end = max(t for t, _ in imus)
    if imu_end <= imu_start:
        raise ValueError('Invalid IMU time range')

    # Both ends of each retained LiDAR scan must be covered by IMU data.
    valid = [(s, e, m) for s, e, m in clouds if imu_start <= s and e <= imu_end]
    dropped = len(clouds) - len(valid)
    print(f'LiDAR: {len(valid)}/{len(clouds)} scans; dropped {dropped} outside IMU range')
    print(f'IMU: {len(imus)} messages')
    if not valid:
        raise ValueError('No LiDAR scan is covered by IMU timestamps')
    if dropped and not args.allow_uncovered_scans:
        raise ValueError('Uncovered scans: crop the forward input, or explicitly use '
                         '--allow-uncovered-scans (the input and output then differ in scan count)')

    lidar_end = max(e for _, e, _ in valid)
    T = max(lidar_end, imu_end)
    reverse_start_ns = T + gap_ns
    C = T + reverse_start_ns

    # Bag time represents availability: cloud at scan completion, IMU at sample time.
    # At equal times, publish IMU first. Header time for clouds is scan start.
    events = [(C - t, 0, t, msg) for t, msg in imus]
    events += [(C - s, 1, e, msg) for s, e, msg in valid]
    events.sort(key=lambda item: (item[0], item[1]))

    # Do not interleave messages when playing the original and reverse bags together.
    # Shift only the bag record time, not physical measurement timestamps.
    bag_shift_ns = max(0, bag_end_ns + gap_ns - events[0][0])
    with rosbag.Bag(args.output, 'w', compression=args.compression) as out:
        for bag_ns, kind, source_ns, msg in events:
            if kind == 0:
                msg.header.stamp = ros_time(C - source_ns)
                msg.angular_velocity.x *= -1
                msg.angular_velocity.y *= -1
                msg.angular_velocity.z *= -1
                topic = args.imu_topic
            else:
                reverse_cloud(msg, C, source_ns, args.method)
                topic = args.lidar_topic
            out.write(topic, msg, ros_time(bag_ns + bag_shift_ns))

    metadata = {
        'schema_version': 1,
        'method': args.method,
        'lidar_topic': args.lidar_topic,
        'imu_topic': args.imu_topic,
        'forward_end_ns': T,
        'forward_lidar_end_ns': lidar_end,
        'forward_imu_end_ns': imu_end,
        'reverse_start_ns': reverse_start_ns,
        'reflection_constant_ns': C,
        'boundary_gap_ns': gap_ns,
        'forward_bag_end_ns': bag_end_ns,
        'reverse_bag_start_ns': events[0][0] + bag_shift_ns,
        'bag_time_shift_ns': bag_shift_ns,
        'dropped_lidar_scans': dropped,
    }
    with open(metadata_path, 'x') as f:
        json.dump(metadata, f, indent=2)
        f.write('\n')
    print(f'Wrote {len(events)} messages: {args.output}')
    print(f'T={T} ns, C={C} ns, bag time shift={bag_shift_ns} ns')
    print(f'Timing metadata: {metadata_path}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', required=True)
    parser.add_argument('--output')
    parser.add_argument('--lidar-topic', default='/velodyne_points')
    parser.add_argument('--imu-topic', default='/imu/data')
    parser.add_argument('--method', choices=['pointwise', 'scanwise'], default='pointwise')
    parser.add_argument('--boundary-gap', type=float, default=1e-6, help='Minimum gap between forward and reverse timestamps in seconds')
    parser.add_argument('--allow-uncovered-scans', action='store_true', help='Explicitly allow dropping LiDAR scans outside the IMU range')
    parser.add_argument('--inspect', type=int, default=0, metavar='N', help='Inspect up to N scans without writing')
    parser.add_argument('--compression', choices=['none', 'lz4', 'bz2'], default='lz4')
    args = parser.parse_args()
    if args.inspect < 0:
        parser.error('--inspect must be nonnegative')
    if args.inspect:
        inspect(args)
    else:
        generate(args)


if __name__ == '__main__':
    main()
