import argparse
import json
import math
from pathlib import Path
import sqlite3
import struct

import cv2
from cv_bridge import CvBridge
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image, Imu


def inspect(bag_directory, output_directory):
    database = sqlite3.connect((bag_directory / "all_bags.db3").as_uri() + "?mode=ro", uri=True)
    topics = list(database.execute("SELECT id, name, type FROM topics ORDER BY id"))
    report = {"database_bytes": (bag_directory / "all_bags.db3").stat().st_size, "topics": []}
    output_directory.mkdir(parents=True, exist_ok=True)
    for topic_id, name, message_type in topics:
        nominal_period = 0.05 if message_type == "sensor_msgs/msg/Image" else 0.005
        count = 0
        first_log = first_header = previous_log = previous_header = None
        maximum_log_gap = maximum_header_gap = 0
        header_duplicates = header_backwards = 0
        large_gaps = []
        rows = database.execute(
            "SELECT timestamp, substr(data, 1, 128) FROM messages "
            "WHERE topic_id = ? ORDER BY timestamp, id", (topic_id,)
        )
        for log_time, prefix in rows:
            byte_order = "<" if prefix[1] == 1 else ">"
            seconds, nanoseconds = struct.unpack_from(byte_order + "iI", prefix, 4)
            header_time = seconds * 1_000_000_000 + nanoseconds
            if first_log is None:
                first_log, first_header = log_time, header_time
            else:
                log_gap = log_time - previous_log
                header_gap = header_time - previous_header
                maximum_log_gap = max(maximum_log_gap, log_gap)
                maximum_header_gap = max(maximum_header_gap, header_gap)
                header_duplicates += header_gap == 0
                header_backwards += header_gap < 0
                if header_gap > 3 * nominal_period * 1e9:
                    large_gaps.append({
                        "at_seconds": round((header_time - first_header) / 1e9, 6),
                        "header_gap_seconds": round(header_gap / 1e9, 6),
                        "bag_gap_seconds": round(log_gap / 1e9, 6),
                    })
            previous_log, previous_header = log_time, header_time
            count += 1
        backwards_in_storage = database.execute(
            "SELECT COUNT(*) FROM (SELECT timestamp, LAG(timestamp) OVER (ORDER BY id) AS previous "
            "FROM messages WHERE topic_id = ?) WHERE timestamp < previous", (topic_id,)
        ).fetchone()[0]
        elapsed = (previous_header - first_header) / 1e9
        topic = {
            "name": name, "type": message_type, "count": count,
            "first_bag_timestamp_ns": first_log, "last_bag_timestamp_ns": previous_log,
            "first_header_timestamp_ns": first_header, "last_header_timestamp_ns": previous_header,
            "header_duration_seconds": elapsed, "mean_header_rate_hz": (count - 1) / elapsed,
            "maximum_bag_gap_seconds": maximum_log_gap / 1e9,
            "maximum_header_gap_seconds": maximum_header_gap / 1e9,
            "duplicate_header_timestamps": header_duplicates,
            "backwards_headers_in_playback_order": header_backwards,
            "backwards_bag_timestamps_in_storage_order": backwards_in_storage,
            "header_gaps_above_three_nominal_periods": large_gaps,
        }
        first_serialized = database.execute(
            "SELECT data FROM messages WHERE topic_id = ? ORDER BY timestamp, id LIMIT 1", (topic_id,)
        ).fetchone()[0]
        if message_type == "sensor_msgs/msg/Image":
            image = deserialize_message(first_serialized, Image)
            topic["image"] = {"width": image.width, "height": image.height, "encoding": image.encoding, "frame_id": image.header.frame_id}
            decoded = CvBridge().imgmsg_to_cv2(image, desired_encoding="bgr8")
            if not cv2.imwrite(str(output_directory / "cam2_first_frame.png"), decoded):
                raise RuntimeError("Could not save the first camera frame")
        elif message_type == "sensor_msgs/msg/Imu":
            first_imu = deserialize_message(first_serialized, Imu)
            nonfinite = 0
            maximum_acceleration = maximum_angular_velocity = 0.0
            for (serialized,) in database.execute("SELECT data FROM messages WHERE topic_id = ?", (topic_id,)):
                imu = deserialize_message(serialized, Imu)
                acceleration = (imu.linear_acceleration.x, imu.linear_acceleration.y, imu.linear_acceleration.z)
                angular_velocity = (imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z)
                nonfinite += not all(math.isfinite(v) for v in acceleration + angular_velocity)
                maximum_acceleration = max(maximum_acceleration, math.sqrt(sum(v * v for v in acceleration)))
                maximum_angular_velocity = max(maximum_angular_velocity, math.sqrt(sum(v * v for v in angular_velocity)))
            topic["imu"] = {"frame_id": first_imu.header.frame_id, "nonfinite_messages": nonfinite,
                            "maximum_acceleration_norm_m_s2": maximum_acceleration,
                            "maximum_angular_velocity_norm_rad_s": maximum_angular_velocity}
        report["topics"].append(topic)
    database.close()
    (output_directory / "input_quality.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("bag_directory", type=Path)
    parser.add_argument("output_directory", type=Path)
    arguments = parser.parse_args()
    inspect(arguments.bag_directory.resolve(), arguments.output_directory.resolve())
