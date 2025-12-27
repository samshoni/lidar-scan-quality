# LiDAR Scan Quality Analyzer (ROS 2)

A ROS 2 node that subscribes to sensor_msgs/msg/LaserScan and publishes + logs scan quality metrics.

## What it measures
- publish_hz: message publish rate observed at the subscriber (arrival-time based)
- jitter_ms: standard deviation of arrival period (stability indicator)
- scan_hz: estimated scan rate from LaserScan timing fields (scan_time or time_increment * N)
- latency_ms: now - header.stamp (best-effort; depends on consistent clocks)
- invalid_pct: percentage of ranges that are inf/nan/out-of-range
- valid_min / valid_mean / valid_max: stats computed only from valid ranges

It also outputs a state:
- OK (within thresholds)
- WARN (invalid_pct/publish_hz/latency exceeded thresholds)

## Topics
- Subscribes: /scan (configurable)
- Publishes: /scan_quality (std_msgs/String)

## Build
cd ~/lidar_quality_ws
colcon build
source install/setup.bash

## Run (basic)
ros2 run lidar_scan_quality scan_quality
ros2 topic echo /scan_quality

## Run with CSV logging (recommended)
ros2 run lidar_scan_quality scan_quality --ros-args \
  -p csv_path:=/home/$USER/scan_quality_log.csv \
  -p csv_flush_every:=5

## Parameters
- scan_topic (string, default /scan)
- window_size (int, default 50)
- warn_invalid_pct (float, default 20.0)
- warn_publish_hz_min (float, default 4.0)
- warn_latency_ms (float, default 200.0)
- csv_path (string, default empty = disabled)
- csv_flush_every (int, default 10)

## Notes / How to interpret
- High invalid_pct often indicates: no reflective surfaces in many angles, too-high range_max,
  sunlight/IR interference, or occlusion.
- If publish_hz differs from scan_hz, it indicates driver publishing behavior (duplicate frames /
  internal loop rate) or LaserScan timing fields not matching hardware reality. The analyzer logs both.
