#!/usr/bin/env python3
import argparse
import math
import os
import rosbag
from reverse_rosbag_pointwise import NS, scan_range


def preprocess(args):
    if os.path.realpath(args.input) == os.path.realpath(args.output) or os.path.exists(args.output):
        raise ValueError('Output already exists or matches input')

    topics = [args.lidar_topic, args.imu_topic]
    scans, imu_times = [], []

    with rosbag.Bag(args.input, 'r') as bag:
        # LiDAR and IMU measurement timestamps
        for topic, msg, _ in bag.read_messages(topics=topics):
            if topic == args.lidar_topic:
                start, end, _, _ = scan_range(msg)
                scans.append((start, end))
            else:
                imu_times.append(msg.header.stamp.to_nsec())

        if not scans or len(imu_times) < 2:
            raise ValueError('Missing LiDAR or IMU data')

        # Original measurement interval
        source_start = min(min(s for s, _ in scans), min(imu_times))
        source_end = max(max(e for _, e in scans), max(imu_times))

        # Requested forward interval
        start_ns = source_start + round(args.start_offset * NS)
        end_ns = source_end if args.end_offset is None else source_start + round(args.end_offset * NS)

        if not source_start <= start_ns < end_ns <= source_end:
            raise ValueError('Requested interval is outside the input measurement range')

        # Extract IMU measurements
        valid_imu_times = [t for t in imu_times if start_ns <= t <= end_ns]

        if len(valid_imu_times) < 2:
            raise ValueError('Insufficient IMU data in the requested interval')

        imu_start = min(valid_imu_times)
        imu_end = max(valid_imu_times)

        if imu_end <= imu_start:
            raise ValueError('Invalid IMU time range')

        # Extract LiDAR scans fully covered by IMU measurements
        valid_scans = [imu_start <= s and e <= imu_end for s, e in scans]

        if not any(valid_scans):
            raise ValueError('No LiDAR scan is covered by IMU timestamps')

        lidar_start = min(s for (s, e), valid in zip(scans, valid_scans) if valid)
        lidar_end = max(e for (s, e), valid in zip(scans, valid_scans) if valid)

        # Actual forward interval
        forward_start = min(lidar_start, imu_start)
        forward_end = max(lidar_end, imu_end)

        # Write the cropped forward bag
        scan_index = 0
        with rosbag.Bag(args.output, 'w', compression=args.compression) as out:
            for topic, msg, bag_time in bag.read_messages(topics=topics):
                if topic == args.lidar_topic:
                    if valid_scans[scan_index]:
                        out.write(topic, msg, bag_time)
                    scan_index += 1
                else:
                    t = msg.header.stamp.to_nsec()
                    if start_ns <= t <= end_ns:
                        out.write(topic, msg, bag_time)

    # Summary
    print(f'LiDAR: {sum(valid_scans)}/{len(scans)} scans')
    print(f'IMU: {len(valid_imu_times)}/{len(imu_times)} messages')
    print(f'Requested start: {(start_ns - source_start) / NS:.9f} s')
    print(f'Requested end:   {(end_ns - source_start) / NS:.9f} s')
    print(f'Actual start:    {(forward_start - source_start) / NS:.9f} s')
    print(f'Actual end:      {(forward_end - source_start) / NS:.9f} s')
    print(f'Forward duration: {(forward_end - forward_start) / NS:.9f} s')
    print(f'Wrote: {args.output}')


def main():
    parser = argparse.ArgumentParser(description='Preprocess a forward LiDAR-IMU rosbag')
    parser.add_argument('--input', required=True)
    parser.add_argument('--output', required=True)
    parser.add_argument('--start-offset', type=float, default=0.0)
    parser.add_argument('--end-offset', type=float, default=None)
    parser.add_argument('--lidar-topic', default='/velodyne_points')
    parser.add_argument('--imu-topic', default='/imu/data')
    parser.add_argument('--compression', choices=['none', 'lz4', 'bz2'], default='lz4')
    args = parser.parse_args()

    if not math.isfinite(args.start_offset) or args.start_offset < 0:
        parser.error('--start-offset must be finite and nonnegative')

    if args.end_offset is not None:
        if not math.isfinite(args.end_offset) or args.end_offset <= args.start_offset:
            parser.error('--end-offset must be greater than --start-offset')

    if args.lidar_topic == args.imu_topic:
        parser.error('LiDAR and IMU topics must be different')

    preprocess(args)


if __name__ == '__main__':
    main()