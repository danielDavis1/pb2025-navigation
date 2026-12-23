#!/usr/bin/env python3
import argparse
import json
import math
import sqlite3
from collections import defaultdict
from pathlib import Path

import rosbag2_py
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from tf2_msgs.msg import TFMessage


ODOM_TOPICS = {
    "/odom": "wheel_odom",
    "/odometry/local": "local_odom",
    "/odometry/lidar_raw": "lidar_raw",
}
CMD_TOPICS = ["/cmd_vel_controller", "/cmd_vel_nav2_result", "/cmd_vel"]
COSTMAP_TOPICS = []


def yaw_from_quat(q):
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


def unwrap(values):
    out = []
    offset = 0.0
    prev = None
    for v in values:
        if prev is not None:
            delta = v + offset - prev
            if delta > math.pi:
                offset -= 2.0 * math.pi
            elif delta < -math.pi:
                offset += 2.0 * math.pi
        out.append(v + offset)
        prev = out[-1]
    return out


def span(values):
    return max(values) - min(values) if values else 0.0


def max_step_xy(xs, ys):
    if len(xs) < 2:
        return 0.0
    return max(math.hypot(xs[i] - xs[i - 1], ys[i] - ys[i - 1]) for i in range(1, len(xs)))


def max_step(values):
    if len(values) < 2:
        return 0.0
    return max(abs(values[i] - values[i - 1]) for i in range(1, len(values)))


def twist_nonzero(msg):
    if isinstance(msg, Twist):
        linear = msg.linear
        angular = msg.angular
    else:
        linear = msg.twist.linear
        angular = msg.twist.angular
    return math.hypot(linear.x, linear.y) > 0.01 or abs(angular.z) > 0.02


def odom_record(msg, t):
    p = msg.pose.pose.position
    q = msg.pose.pose.orientation
    return {"t": t, "x": p.x, "y": p.y, "yaw": yaw_from_quat(q)}


def tf_record(msg, t):
    p = msg.transform.translation
    q = msg.transform.rotation
    return {"t": t, "x": p.x, "y": p.y, "yaw": yaw_from_quat(q)}


def costmap_record(msg, t):
    occupied = 0
    lethal = 0
    for cell in msg.data:
        if cell > 0:
            occupied += 1
        if cell >= 100:
            lethal += 1
    return {"t": t, "occupied": occupied, "lethal": lethal}


def metrics_pose(records):
    if not records:
        return {"count": 0}
    xs = [r["x"] for r in records]
    ys = [r["y"] for r in records]
    yaws = unwrap([r["yaw"] for r in records])
    return {
        "count": len(records),
        "xy_span_m": math.hypot(span(xs), span(ys)),
        "x_span_m": span(xs),
        "y_span_m": span(ys),
        "yaw_span_deg": math.degrees(span(yaws)),
        "max_step_m": max_step_xy(xs, ys),
        "max_step_yaw_deg": math.degrees(max_step(yaws)),
    }


def metrics_costmap(records):
    if not records:
        return {"count": 0}
    occupied = [r["occupied"] for r in records]
    lethal = [r["lethal"] for r in records]
    return {
        "count": len(records),
        "occupied_cell_span": span(occupied),
        "lethal_cell_span": span(lethal),
        "occupied_max": max(occupied),
        "lethal_max": max(lethal),
    }


def phase_filter(records, start, end):
    return [r for r in records if start <= r["t"] <= end]


def default_phases(start_time, end_time):
    duration = end_time - start_time
    static_end = start_time + min(60.0, max(10.0, duration * 0.25))
    return {
        "static_phase": (start_time, static_end),
        "full_bag": (start_time, end_time),
    }


def read_bag(bag_path):
    db_files = sorted(Path(bag_path).glob("*.db3"))
    if not db_files:
        raise FileNotFoundError(f"no sqlite db3 found in {bag_path}")
    data = defaultdict(list)
    times = []
    costmap_seen = defaultdict(int)
    all_topic_types = {}
    selected = set(ODOM_TOPICS) | set(CMD_TOPICS) | set(COSTMAP_TOPICS) | {"/tf"}

    for db in db_files:
        conn = sqlite3.connect(str(db))
        topics = {
            row[0]: {"name": row[1], "type": row[2]}
            for row in conn.execute("select id, name, type from topics")
        }
        all_topic_types.update({v["name"]: v["type"] for v in topics.values()})
        selected_ids = [tid for tid, info in topics.items() if info["name"] in selected]
        msg_types = {
            info["name"]: get_message(info["type"])
            for tid, info in topics.items()
            if tid in selected_ids
        }
        if not selected_ids:
            conn.close()
            continue
        placeholders = ",".join("?" for _ in selected_ids)
        query = f"select topic_id, timestamp, data from messages where topic_id in ({placeholders}) order by timestamp"
        for topic_id, stamp, raw in conn.execute(query, selected_ids):
            topic = topics[topic_id]["name"]
            t = stamp / 1e9
            times.append(t)
            raw = bytes(raw)
            if topic in ODOM_TOPICS:
                msg = deserialize_message(raw, msg_types[topic])
                data[ODOM_TOPICS[topic]].append(odom_record(msg, t))
            elif topic == "/tf":
                msg = deserialize_message(raw, TFMessage)
                for tr in msg.transforms:
                    if tr.header.frame_id == "odom" and tr.child_frame_id == "base_footprint":
                        data["odom_base_tf"].append(tf_record(tr, t))
                    elif tr.header.frame_id == "map" and tr.child_frame_id == "odom":
                        data["map_odom_tf"].append(tf_record(tr, t))
            elif topic in CMD_TOPICS:
                msg = deserialize_message(raw, msg_types[topic])
                data[topic.strip("/")].append({"t": t, "nonzero": twist_nonzero(msg)})
            elif topic in COSTMAP_TOPICS:
                costmap_seen[topic] += 1
                if costmap_seen[topic] % 10 != 1:
                    continue
                msg = deserialize_message(raw, msg_types[topic])
                data[topic.strip("/").replace("/", "_")].append(costmap_record(msg, t))
        conn.close()

    if not times:
        raise RuntimeError("no selected messages found in bag")
    return data, min(times), max(times), all_topic_types


def summarize(data, phases):
    result = {"phases": {}}
    for name, (start, end) in phases.items():
        phase = {}
        for key in ["wheel_odom", "local_odom", "lidar_raw", "aft_mapped", "lidar_odometry", "odom_base_tf", "map_odom_tf"]:
            phase[key] = metrics_pose(phase_filter(data[key], start, end))
        for key in ["local_costmap_costmap", "local_costmap_costmap_raw"]:
            phase[key] = metrics_costmap(phase_filter(data[key], start, end))
        for key in ["cmd_vel_controller", "cmd_vel_nav2_result", "cmd_vel"]:
            records = phase_filter(data[key], start, end)
            nonzero = sum(1 for r in records if r["nonzero"])
            phase[key] = {
                "count": len(records),
                "nonzero_ratio": nonzero / len(records) if records else 0.0,
                "last_nonzero_time": max((r["t"] for r in records if r["nonzero"]), default=None),
            }
        result["phases"][name] = phase
    return result


def conclusion(summary):
    static = summary["phases"].get("static_phase", {})
    local = static.get("local_odom", {})
    lidar = static.get("lidar_raw", {})
    aft = static.get("aft_mapped", {})
    if aft.get("xy_span_m", 0.0) > 0.05 and lidar.get("xy_span_m", 0.0) > 0.05:
        if local.get("xy_span_m", 0.0) > 0.03:
            return "point_lio_contaminates_ekf_local_likely"
        return "point_lio_jitters_but_local_ekf_contains_it"
    return "unknown"


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--bag", required=True)
    parser.add_argument("--output-json", required=True)
    args = parser.parse_args()

    data, start, end, topic_types = read_bag(Path(args.bag))
    phases = default_phases(start, end)
    summary = summarize(data, phases)
    summary["bag"] = args.bag
    summary["start_time"] = start
    summary["end_time"] = end
    summary["duration_sec"] = end - start
    summary["topics"] = sorted(topic_types)
    summary["conclusion"] = conclusion(summary)

    out = Path(args.output_json)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(summary, indent=2, sort_keys=True), encoding="utf-8")
    print(json.dumps(summary["conclusion"]))


if __name__ == "__main__":
    main()
