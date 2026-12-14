import contextlib
import importlib.util
import io
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

import rosbag
from geometry_msgs.msg import TransformStamped
from rospy.rostime import Time
from sensor_msgs.msg import Imu
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from velodyne_msgs.msg import VelodynePacket, VelodyneScan


SCRIPT = Path(__file__).resolve().parents[1] / "reverse_rosbag_roundtrip.py"
SPEC = importlib.util.spec_from_file_location("reverse_rosbag_roundtrip", SCRIPT)
generator = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(generator)


def serialized(message):
    # rosbag may load a dynamically generated class with tuple-valued arrays.
    buffer = io.BytesIO()
    message.serialize(buffer)
    return buffer.getvalue()


class OutputPathTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.source = self.root / "input.bag"
        self.source.write_bytes(b"original input must survive")

    def assert_cli_rejects(self, arguments):
        with patch.object(sys, "argv", [str(SCRIPT), "--input", str(self.source)] + arguments):
            with patch.object(generator.rosbag, "Bag") as bag:
                with contextlib.redirect_stderr(io.StringIO()):
                    with self.assertRaises(SystemExit) as error:
                        generator.main()
                self.assertEqual(error.exception.code, 2)
                bag.assert_not_called()
        self.assertEqual(self.source.read_bytes(), b"original input must survive")

    def test_input_output_collision_in_all_modes(self):
        for mode, option in [("roundtrip", "--output"),
                             ("reverse_only", "--output"),
                             ("both", "--output-reverse-only")]:
            with self.subTest(mode=mode):
                self.assert_cli_rejects(["--mode", mode, option, str(self.source)])

    def test_relative_path_alias(self):
        self.assert_cli_rejects(["--output", os.path.relpath(self.source)])

    def test_input_symlink_and_hardlink_aliases(self):
        symlink = self.root / "symlink.bag"
        symlink.symlink_to(self.source)
        hardlink = self.root / "hardlink.bag"
        os.link(self.source, hardlink)
        for alias in [symlink, hardlink]:
            with self.subTest(alias=alias.name):
                self.assert_cli_rejects(["--output", str(alias)])

    def test_output_collisions_including_nonexistent_symlink_target(self):
        directory_alias = self.root / "alias"
        directory_alias.symlink_to(self.root, target_is_directory=True)
        first = self.root / "output.bag"
        for second in [first, directory_alias / "output.bag"]:
            with self.subTest(second=str(second)):
                self.assert_cli_rejects([
                    "--mode", "both", "--output-roundtrip", str(first),
                    "--output-reverse-only", str(second),
                ])
                self.assertFalse(first.exists())

    def test_output_hardlink_collision(self):
        first = self.root / "first.bag"
        second = self.root / "second.bag"
        first.write_bytes(b"existing output")
        os.link(first, second)
        self.assert_cli_rejects([
            "--mode", "both", "--output-roundtrip", str(first),
            "--output-reverse-only", str(second),
        ])
        self.assertEqual(first.read_bytes(), b"existing output")

    def test_distinct_output_paths_are_accepted(self):
        generator.validate_output_paths(self.source, [
            self.root / "roundtrip.bag", self.root / "reverse_only.bag",
        ])


class RosbagTimestampTests(unittest.TestCase):
    def test_both_modes_preserve_sensor_timing_and_message_contents(self):
        # Different bag/header epochs, irregular topic endpoints and nanosecond stamps.
        header_base = 1_500_000_000_123_456_789
        bag_base = 1_700_000_000_987_654_321

        def stamp(base, offset):
            seconds, nanos = divmod(base + offset, 1_000_000_000)
            return Time(seconds, nanos)

        records = []
        for index, offset in enumerate([0, 5_000_000_000, 5_020_000_000, 10_000_000_000]):
            msg = Imu()
            msg.header.seq = index
            msg.header.stamp = stamp(header_base, offset)
            msg.angular_velocity.x = 1.25
            msg.linear_acceleration.z = 9.8
            records.append(("/imu/data", msg, stamp(bag_base, offset)))

        for index, offset in enumerate([50_000_000, 5_000_000_000, 9_900_000_000]):
            msg = VelodyneScan()
            msg.header.seq = index
            msg.header.stamp = stamp(header_base, offset)
            for delta in [12345, 23456]:
                packet = VelodynePacket()
                packet.stamp = stamp(header_base, offset + delta)
                packet.data = bytes([index + 1]) * 1206
                msg.packets.append(packet)
            records.append(("/velodyne_packets", msg, stamp(bag_base, offset)))

        for offsets in [[4_000_000_000, 4_010_000_000], [8_000_000_000]]:
            transforms = []
            for offset in offsets:
                transform = TransformStamped()
                transform.header.stamp = stamp(header_base, offset)
                transform.child_frame_id = str(offset)
                transforms.append(transform)
            records.append(("/tf", TFMessage(transforms), stamp(bag_base, offsets[0])))

        static = TransformStamped()
        # Must not affect the common dynamic header bounds.
        static.header.stamp = stamp(header_base, 100_000_000_000)
        records.append(("/tf_static", TFMessage([static]), stamp(bag_base, 0)))
        records.append(("/plain", String("no header"), stamp(bag_base, 100_000_000)))
        records.append(("/plain", String("last"), stamp(bag_base, 6_000_000_000)))
        records.sort(key=lambda row: row[2].to_nsec())

        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / "input.bag"
            with rosbag.Bag(str(source), "w") as bag:
                for topic, msg, time in records:
                    bag.write(topic, msg, time)
            source_bytes = source.read_bytes()
            result = subprocess.run([
                sys.executable, "-B", str(SCRIPT), "--input", str(source),
                "--mode", "both", "--compression", "none",
            ], capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            self.assertEqual(source.read_bytes(), source_bytes)

            last_index = {topic: i for i, (topic, _, _) in enumerate(records)}
            for mode in ["roundtrip", "reverse_only"]:
                with self.subTest(mode=mode):
                    path = source.with_name("input_" + mode + ".bag")
                    with rosbag.Bag(str(path), "r") as bag:
                        actual = list(bag.read_messages())
                    if mode == "roundtrip":
                        self.assertEqual(
                            [(topic, serialized(msg), time.to_nsec())
                             for topic, msg, time in actual[:len(records)]],
                            [(topic, serialized(msg), time.to_nsec())
                             for topic, msg, time in records],
                        )
                        actual = actual[len(records):]
                        expected = [row for i, row in reversed(list(enumerate(records)))
                                    if row[0] != "/tf_static" and i != last_index[row[0]]]
                        header_sum = 2 * (header_base + 10_000_000_000)
                        bag_sum = 2 * (bag_base + 10_000_000_000)
                    else:
                        static_records = [row for row in actual if row[0] == "/tf_static"]
                        self.assertEqual(len(static_records), 1)
                        self.assertEqual(serialized(static_records[0][1]), serialized(TFMessage([static])))
                        self.assertEqual(static_records[0][2].to_nsec(), bag_base)
                        actual = [row for row in actual if row[0] != "/tf_static"]
                        expected = [row for row in reversed(records) if row[0] != "/tf_static"]
                        header_sum = 2 * header_base + 10_000_000_000
                        bag_sum = 2 * bag_base + 10_000_000_000

                    self.assertEqual(len(actual), len(expected))
                    # Bag readers may reorder records with equal bag timestamps.
                    def key(row):
                        topic, msg, _ = row
                        return topic, getattr(getattr(msg, "header", None), "seq", 0), str(msg) if topic == "/plain" else ""
                    for new, old in zip(sorted(actual, key=key), sorted(expected, key=key)):
                        topic, msg, time = new
                        self.assertEqual(topic, old[0])
                        self.assertEqual(time.to_nsec(), bag_sum - old[2].to_nsec())
                        new_headers = list(generator.message_headers(msg))
                        old_headers = list(generator.message_headers(old[1]))
                        for new_header, old_header in zip(new_headers, old_headers):
                            self.assertEqual(new_header.stamp.to_nsec(),
                                             header_sum - old_header.stamp.to_nsec())
                        if topic == "/imu/data":
                            self.assertEqual(msg.angular_velocity.x, -1.25)
                            self.assertEqual(msg.linear_acceleration.z, 9.8)
                        if topic == "/velodyne_packets":
                            for packet, old_packet in zip(msg.packets, old[1].packets):
                                self.assertEqual(packet.data, old_packet.data)
                                self.assertEqual(packet.stamp.to_nsec() - msg.header.stamp.to_nsec(),
                                                 old_packet.stamp.to_nsec() - old[1].header.stamp.to_nsec())

    def test_headerless_bag(self):
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / "input.bag"
            with rosbag.Bag(str(source), "w") as bag:
                for sec in [1, 2, 3]:
                    bag.write("/plain", String(str(sec)), Time(sec))
            result = subprocess.run([
                sys.executable, "-B", str(SCRIPT), "--input", str(source),
                "--mode", "both", "--compression", "none",
            ], capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            with rosbag.Bag(str(source.with_name("input_reverse_only.bag"))) as bag:
                self.assertEqual([(msg.data, t.to_sec()) for _, msg, t in bag.read_messages()],
                                 [("3", 1.0), ("2", 2.0), ("1", 3.0)])


if __name__ == "__main__":
    unittest.main()
