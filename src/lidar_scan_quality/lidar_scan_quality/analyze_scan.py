#!/usr/bin/env python3
import math
from collections import deque

import csv
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


def _is_invalid(r: float, rmin: float, rmax: float) -> bool:
    return (r is None) or math.isnan(r) or math.isinf(r) or (r < rmin) or (r > rmax)


class ScanQualityAnalyzer(Node):
    """
    Publishes scan quality stats to /scan_quality as a String for simplicity.

    Key improvements vs. naive version:
    - publish_hz computed from message arrival time
    - scan_hz computed from LaserScan.scan_time (if available) or (N * time_increment)
    - latency_ms computed from now - header.stamp (if clock domains allow)
    - jitter_ms from arrival period variability
    - warning state based on thresholds
    """

    def __init__(self):
        super().__init__('scan_quality_analyzer')

        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('window_size', 50)
        self.declare_parameter('warn_invalid_pct', 20.0)
        self.declare_parameter('warn_publish_hz_min', 4.0)
        self.declare_parameter('warn_latency_ms', 200.0)

        self.declare_parameter('csv_path', '')  # e.g. /home/sam/lidar_scan_quality.csv
        self.declare_parameter('csv_flush_every', 10)

        self.csv_path = self.get_parameter('csv_path').get_parameter_value().string_value
        self.csv_flush_every = int(self.get_parameter('csv_flush_every').get_parameter_value().integer_value)
        if self.csv_flush_every < 1:
            self.csv_flush_every = 1

        self._csv_file = None
        self._csv_writer = None
        self._csv_rows = 0

        if self.csv_path:
            Path(self.csv_path).parent.mkdir(parents=True, exist_ok=True)
            self._csv_file = open(self.csv_path, "w", newline="")
            self._csv_writer = csv.writer(self._csv_file)
            self._csv_writer.writerow([
                "t_ros_ns","topic","state","publish_hz","jitter_ms","scan_hz","latency_ms",
                "total","valid","invalid","invalid_pct","range_min","range_max","valid_min","valid_mean","valid_max"
            ])
            self._csv_file.flush()
            self.get_logger().info(f"CSV logging enabled: {self.csv_path}")

        self.scan_topic = self.get_parameter('scan_topic').get_parameter_value().string_value
        self.window_size = int(self.get_parameter('window_size').get_parameter_value().integer_value)
        if self.window_size < 5:
            self.window_size = 5

        self.warn_invalid_pct = float(self.get_parameter('warn_invalid_pct').value)
        self.warn_publish_hz_min = float(self.get_parameter('warn_publish_hz_min').value)
        self.warn_latency_ms = float(self.get_parameter('warn_latency_ms').value)

        self._arrival_times = deque(maxlen=self.window_size)
        self._periods_ns = deque(maxlen=self.window_size - 1)

        self.pub = self.create_publisher(String, '/scan_quality', 10)
        self.sub = self.create_subscription(
            LaserScan,
            self.scan_topic,
            self._cb_scan,
            qos_profile_sensor_data
        )

        self.get_logger().info(f"Listening on: {self.scan_topic}")
        self.get_logger().info("Publishing: /scan_quality (std_msgs/String)")

    def _cb_scan(self, msg: LaserScan):
        now_ns = self.get_clock().now().nanoseconds

        # Arrival time / publish rate / jitter
        if self._arrival_times:
            period_ns = now_ns - self._arrival_times[-1]
            if period_ns > 0:
                self._periods_ns.append(period_ns)
        self._arrival_times.append(now_ns)

        publish_hz = 0.0
        if len(self._arrival_times) >= 2:
            dt_ns = self._arrival_times[-1] - self._arrival_times[0]
            if dt_ns > 0:
                publish_hz = (len(self._arrival_times) - 1) / (dt_ns / 1e9)

        jitter_ms = 0.0
        if len(self._periods_ns) >= 5:
            periods_s = [p / 1e9 for p in self._periods_ns]
            mean = sum(periods_s) / len(periods_s)
            var = sum((x - mean) ** 2 for x in periods_s) / len(periods_s)
            jitter_ms = (var ** 0.5) * 1000.0

        # Scan rate from message timing
        n = len(msg.ranges)
        scan_hz = 0.0
        if msg.scan_time and msg.scan_time > 0.0:
            scan_hz = 1.0 / msg.scan_time
        elif msg.time_increment and msg.time_increment > 0.0 and n > 0:
            scan_hz = 1.0 / (msg.time_increment * n)

        # Latency (best-effort)
        latency_ms = -1.0
        try:
            stamp_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
            if stamp_ns > 0:
                latency_ms = (now_ns - stamp_ns) / 1e6
        except Exception:
            pass

        # Valid/invalid stats
        rmin = float(msg.range_min)
        rmax = float(msg.range_max)

        valid = 0
        invalid = 0
        vmin = None
        vmax = None
        vsum = 0.0

        for r in msg.ranges:
            if _is_invalid(r, rmin, rmax):
                invalid += 1
                continue
            valid += 1
            vsum += r
            if vmin is None or r < vmin:
                vmin = r
            if vmax is None or r > vmax:
                vmax = r

        total = valid + invalid
        invalid_pct = (invalid / total * 100.0) if total > 0 else 0.0
        vmean = (vsum / valid) if valid > 0 else 0.0
        vmin_out = vmin if vmin is not None else 0.0
        vmax_out = vmax if vmax is not None else 0.0

        # Warning logic (simple but useful)
        state = "OK"
        reasons = []
        if invalid_pct >= self.warn_invalid_pct:
            state = "WARN"
            reasons.append(f"invalid_pct>={self.warn_invalid_pct:.1f}")
        if publish_hz > 0.0 and publish_hz < self.warn_publish_hz_min:
            state = "WARN"
            reasons.append(f"publish_hz<{self.warn_publish_hz_min:.1f}")
        if latency_ms >= 0.0 and latency_ms > self.warn_latency_ms:
            state = "WARN"
            reasons.append(f"latency_ms>{self.warn_latency_ms:.0f}")

        reason_str = ",".join(reasons) if reasons else "-"

        out = String()
        out.data = (
            f"state={state} reason={reason_str} "
            f"topic={self.scan_topic} "
            f"publish_hz={publish_hz:.2f} jitter_ms={jitter_ms:.1f} "
            f"scan_hz={scan_hz:.2f} latency_ms={latency_ms:.1f} "
            f"total={total} valid={valid} invalid={invalid} invalid_pct={invalid_pct:.1f}% "
            f"range_min={rmin:.3f} range_max={rmax:.3f} "
            f"valid_min={vmin_out:.3f} valid_mean={vmean:.3f} valid_max={vmax_out:.3f}"
        )
        self.pub.publish(out)

        if self._csv_writer is not None:
            self._csv_writer.writerow([
                now_ns, self.scan_topic, state, f"{publish_hz:.3f}", f"{jitter_ms:.3f}", f"{scan_hz:.3f}", f"{latency_ms:.3f}",
                total, valid, invalid, f"{invalid_pct:.3f}", f"{rmin:.6f}", f"{rmax:.6f}", f"{vmin_out:.6f}", f"{vmean:.6f}", f"{vmax_out:.6f}"
            ])
            self._csv_rows += 1
            if (self._csv_rows % self.csv_flush_every) == 0:
                self._csv_file.flush()


def main():
    rclpy.init()
    node = ScanQualityAnalyzer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if getattr(node, '_csv_file', None) is not None:
            node._csv_file.flush()
            node._csv_file.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
