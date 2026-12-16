# Reverse Rosbag

## 仮想復路rosbagの生成

```bash
cd ~/vloop/reverse

INPUT_BAG="/path/to/input.bag"
OUTPUT_BAG="/path/to/output_reverse_scanwise.bag"
```

Scanwise
```bash
python3 reverse_rosbag_scanwise.py \
    --input "$INPUT_BAG" \
    --output "$OUTPUT_BAG" \
    --mode reverse_only \
    --imu-topic /imu/data \
    --reverse-imu gyro \
    --skip-topics /clock /rosout /rosout_agg /camera_1/image_raw /velodyne_packets \
    --compression lz4
```

Pointwise
```bash
python3 reverse_pointcloud_rosbag.py \
    --input "$INPUT_BAG" \
    --output "$OUTPUT_BAG" \
    --lidar-topic /velodyne_points \
    --imu-topic /imu/data \
    --compression lz4
```