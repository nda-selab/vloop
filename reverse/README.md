# Reverse Rosbag

## Recommended: reusable reverse-only rosbag (PointCloud2 + IMU)

Use a single reverse bag for both separate and continuous SLAM experiments.
The input must contain PointCloud2 with a scalar float32/float64 relative
`time` field in seconds, plus IMU messages with synchronized ROS headers.
Use the same input bag for forward playback.

```bash
python3 reverse/reverse_rosbag_pointwise.py \
    --input forward.bag \
    --output reverse.bag \
    --method pointwise \
    --lidar-topic /velodyne_points \
    --imu-topic /imu/data \
    --compression lz4
```

Use `--method scanwise` with a different output filename to preserve
original within-scan ordering while reflecting each full scan interval.
Pointwise reverses the acquisition order and relative time of each point.
The older `reverse_rosbag_scanwise.py` and its roundtrip modes are retained
for reproducing historical experiments, not for the new common timeline.

The shared sensor-time anchor T is the latest retained LiDAR point or IMU
sample. Exact reversal uses `C = 2*T + gap` in integer nanoseconds.
The default gap is 1 microsecond, to avoid duplicating the terminal IMU
timestamp when the bags are replayed together. All reverse measurements
use the same constant C; the inverse is `t_forward = C - t_reverse`.
PointCloud2 headers identify reflected scan starts, and the bag record
times identify scan completions. A separate record-time shift is applied
if needed to keep the original and reverse bag playback intervals disjoint.
It does not affect header time or the reflection constant.

The generator writes `reverse.bag.json` next to the output. Keep and pass it
to the optimization scripts using `--time-metadata`. The trajectory CSVs
must preserve absolute ROS header timestamps in seconds.

The generator rejects LiDAR scans not fully covered by the IMU time range
by default. For a symmetric experiment, crop the forward input as needed.
`--allow-uncovered-scans` explicitly permits dropping such scans from the
reverse bag; the original input may then have more scans than the reverse.
The metadata records the dropped scan count.

## ROS 1 playback

Play only the same LiDAR/IMU topics used for generation. If static TF is
needed, provide it separately; the new reverse bag contains only these two
sensor topics.

Continuous (non-split) SLAM:

```bash
rosbag play forward.bag reverse.bag --topics /velodyne_points /imu/data
```

Separate (split) SLAM (restart the estimator between runs):

```bash
rosbag play forward.bag --topics /velodyne_points /imu/data
# Restart the estimator.
rosbag play reverse.bag --topics /velodyne_points /imu/data
```

The playback record-time shift is calculated only for the selected LiDAR
and IMU topics. Do not include other recorded topics without separately
checking their timing. The shift may make recorded playback time differ
from measurement header time; check nodes that depend on /clock or wall
time. The forward/reverse boundary still does not guarantee a physically
continuous velocity or angular-velocity state.

Historical scanwise usage: [doc/reverse_rosbag_scanwise.md](doc/reverse_rosbag_scanwise.md).
