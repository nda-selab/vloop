"""Synthetic checks for the reusable reverse bag without a ROS runtime."""
import importlib.util
import json
import struct
import sys
import tempfile
import types
import unittest
from pathlib import Path
from unittest.mock import patch


class Stamp:
    def __init__(self, secs, nsecs=0):
        self.ns = secs * 1_000_000_000 + nsecs

    def to_nsec(self):
        return self.ns


class Bag:
    def __init__(self, path, mode, **kwargs):
        self.mode = mode

    def __enter__(self):
        return self

    def __exit__(self, *args):
        pass

    def read_messages(self, topics):
        yield from self.input_messages

    def write(self, topic, msg, t):
        self.output_messages.append((topic, msg, t))


def load_generator():
    sensor = types.ModuleType('sensor_msgs.msg')
    sensor.PointField = types.SimpleNamespace(FLOAT32=7, FLOAT64=8)
    fake_modules = {
        'rosbag': types.SimpleNamespace(Bag=Bag),
        'rospy': types.ModuleType('rospy'),
        'rospy.rostime': types.SimpleNamespace(Time=Stamp),
        'sensor_msgs': types.ModuleType('sensor_msgs'),
        'sensor_msgs.msg': sensor,
    }
    path = Path(__file__).resolve().parents[1] / 'reverse_rosbag_pointwise.py'
    spec = importlib.util.spec_from_file_location('reusable_reverse_test', path)
    module = importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules, fake_modules):
        spec.loader.exec_module(module)
    return module


def make_imu(ns):
    return types.SimpleNamespace(
        header=types.SimpleNamespace(stamp=Stamp(*divmod(ns, 10**9))),
        angular_velocity=types.SimpleNamespace(x=1., y=2., z=3.))


def make_cloud():
    return types.SimpleNamespace(
        fields=[types.SimpleNamespace(name='time', count=1, datatype=8, offset=4)],
        is_bigendian=False, height=1, width=3, point_step=12, row_step=36,
        header=types.SimpleNamespace(stamp=Stamp(99, 900_000_000)),
        data=b''.join(struct.pack('<id', i, t) for i, t in enumerate([0., .05, .1])))


class ReusableReverseTests(unittest.TestCase):
    def test_both_methods(self):
        mod = load_generator()
        for method in ('pointwise', 'scanwise'):
            with self.subTest(method=method), tempfile.TemporaryDirectory() as tmp:
                Bag.input_messages = [
                    ('/imu/data', make_imu(99_890_000_000), Stamp(99, 900_000_000)),
                    ('/velodyne_points', make_cloud(), Stamp(100, 20_000_000)),
                    ('/imu/data', make_imu(100_010_000_000), Stamp(100, 30_000_000)),
                ]
                Bag.output_messages = []
                args = types.SimpleNamespace(
                    input=f'{tmp}/forward.bag', output=f'{tmp}/reverse.bag',
                    lidar_topic='/velodyne_points', imu_topic='/imu/data',
                    boundary_gap=1e-6, allow_uncovered_scans=False,
                    compression='none', method=method)
                mod.generate(args)
                metadata = json.loads(Path(args.output + '.json').read_text())
                self.assertEqual(metadata['forward_end_ns'], 100_010_000_000)
                self.assertEqual(metadata['reflection_constant_ns'], 200_020_001_000)
                self.assertGreater(metadata['reverse_bag_start_ns'], metadata['forward_bag_end_ns'])
                self.assertEqual(Bag.output_messages[0][1].header.stamp.to_nsec(), 100_010_001_000)
                self.assertEqual(Bag.output_messages[0][1].angular_velocity.x, -1.)
                cloud_events = [(m, t) for topic, m, t in Bag.output_messages if topic == '/velodyne_points']
                cloud, record_time = cloud_events[0]
                values = list(struct.iter_unpack('<id', cloud.data))
                self.assertEqual([point for point, _ in values],
                                 [2, 1, 0] if method == 'pointwise' else [0, 1, 2])
                for (_, actual), expected in zip(values, [0., .05, .1]):
                    self.assertAlmostEqual(actual, expected)
                self.assertEqual(cloud.header.stamp.to_nsec(), 100_020_001_000)
                self.assertEqual(record_time.to_nsec() - metadata['bag_time_shift_ns'],
                                 cloud.header.stamp.to_nsec() + 100_000_000)


if __name__ == '__main__':
    unittest.main()
