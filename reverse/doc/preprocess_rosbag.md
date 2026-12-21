# Preprocess Rosbag

## Usage

最初の140秒間を使用する場合
```bash
python3 reverse/preprocess_rosbag.py \
    --input /path/to/input.bag \
    --output /path/to/output_forward_140s.bag \
    --start-offset 0.0 \
    --end-offset 140.0 \
    --lidar-topic /velodyne_points \
    --imu-topic /imu/data \
    --compression lz4
```