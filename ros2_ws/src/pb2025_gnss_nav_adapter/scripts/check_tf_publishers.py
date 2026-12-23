#!/usr/bin/env python3

import argparse
import subprocess
import threading
from pathlib import Path
from typing import Any, Optional

import rclpy
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener
import yaml


REQUIRED_EDGES = [
    ("map", "odom"),
    ("odom", "base_footprint"),
    ("base_footprint", "gps_link"),
]


def write_yaml(path: Path, frames_text: str) -> None:
    path.write_text(frames_text if frames_text.endswith("\n") else frames_text + "\n", encoding="utf-8")


def find_edge(frames: dict[str, dict[str, Any]], parent: str, child: str) -> list[dict[str, Any]]:
    info = frames.get(child)
    if not info:
        return []
    if info.get("parent") != parent:
        return []
    return [info]


def publisher(info: dict[str, Any]) -> str:
    return str(info.get("broadcaster") or info.get("authority") or "unknown")


class TfCheckNode(Node):
    def __init__(self, wait_time: float) -> None:
        super().__init__("check_tf_publishers")
        self.wait_time = wait_time
        self.buffer = Buffer(node=self)
        self.listener = TransformListener(self.buffer, self, spin_thread=False)

def run_view_frames(output_prefix: Path, wait_time: float) -> tuple[bool, str]:
    cmd = [
        "ros2",
        "run",
        "tf2_tools",
        "view_frames",
        "--wait-time",
        str(wait_time),
        "-o",
        str(output_prefix),
    ]
    try:
        result = subprocess.run(
            cmd,
            text=True,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            timeout=max(wait_time + 20.0, 25.0),
            check=False,
        )
        return result.returncode == 0, result.stdout
    except Exception as exc:
        return False, str(exc)


def write_summary(
    path: Path,
    frames: dict[str, dict[str, Any]],
    yaml_text: str,
    wait_time: float,
    view_frames_ok: bool,
    view_frames_output: str,
) -> None:
    lines = [
        "# TF Publisher Summary",
        "",
        f"- capture_wait_time_sec: `{wait_time}`",
        "",
        "## Required Edges",
        "",
        "| edge | status | publisher | note |",
        "|---|---|---|---|",
    ]

    for parent, child in REQUIRED_EDGES:
        matches = find_edge(frames, parent, child)
        if not matches:
            lines.append(f"| `{parent}->{child}` | MISSING | n/a | edge not found |")
            continue
        pubs = sorted({publisher(m) for m in matches})
        status = "OK" if len(pubs) == 1 else "RISK"
        note = "single broadcaster observed" if len(pubs) == 1 else "multiple broadcasters suspected"
        lines.append(f"| `{parent}->{child}` | {status} | `{', '.join(pubs)}` | {note} |")

    gimbal_frames = sorted(name for name in frames if "gimbal_yaw_fake" in name)
    lines.extend([
        "",
        "## Main Chain Risks",
        "",
    ])
    if gimbal_frames:
        lines.append(f"- `gimbal_yaw_fake` appears in TF frames: `{', '.join(gimbal_frames)}`.")
    else:
        lines.append("- `gimbal_yaw_fake` was not found in the captured TF tree.")

    lines.extend([
        "- `map->odom` should be published only by `ekf_global_node` in this diagnostic launch.",
        "- `odom->base_footprint` should be published only by `ekf_local` in this diagnostic launch.",
        "- `base_footprint->gps_link` should be a static transform.",
        "- If a publisher cannot be inferred from the TF YAML, verify with `ros2 topic info /tf --verbose` while the graph is running.",
        "",
        "## view_frames",
        "",
        f"- status: {'OK' if view_frames_ok else 'FAILED'}",
        "",
        "```text",
        view_frames_output.strip(),
        "```",
        "",
        "## frames.yaml",
        "",
        "```yaml",
        yaml_text.strip(),
        "```",
        "",
    ])
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def main() -> int:
    parser = argparse.ArgumentParser(description="Check the GNSS diagnostic TF tree and write a Markdown summary.")
    parser.add_argument("--output-md", default="diagnostics/tf/tf_summary.md")
    parser.add_argument("--frames-yaml", default="diagnostics/tf/frames.yaml")
    parser.add_argument("--wait-time", type=float, default=5.0)
    args = parser.parse_args()

    output_md = Path(args.output_md).expanduser()
    frames_yaml = Path(args.frames_yaml).expanduser()
    output_md.parent.mkdir(parents=True, exist_ok=True)
    frames_yaml.parent.mkdir(parents=True, exist_ok=True)

    rclpy.init(args=None)
    node = TfCheckNode(wait_time=args.wait_time)
    stop_event = threading.Event()
    spin_thread = threading.Thread(target=_spin_node, args=(node, stop_event), daemon=True)
    spin_thread.start()
    try:
        view_frames_ok, view_frames_output = run_view_frames(frames_yaml.with_suffix(""), args.wait_time)
        yaml_text = node.buffer.all_frames_as_yaml()
        loaded = yaml.safe_load(yaml_text) or {}
        frames = loaded if isinstance(loaded, dict) else {}
    finally:
        stop_event.set()
        spin_thread.join(timeout=2.0)
        node.destroy_node()
        rclpy.shutdown()

    write_yaml(frames_yaml, yaml_text)
    write_summary(output_md, frames, yaml_text, args.wait_time, view_frames_ok, view_frames_output)
    print(f"frames_yaml={frames_yaml}")
    print(f"tf_summary_written={output_md}")
    required_ok = all(find_edge(frames, parent, child) for parent, child in REQUIRED_EDGES)
    return 0 if (view_frames_ok and required_ok) else 1


def _spin_node(node: Node, stop_event: threading.Event) -> None:
    while rclpy.ok() and not stop_event.is_set():
        rclpy.spin_once(node, timeout_sec=0.1)


if __name__ == "__main__":
    raise SystemExit(main())
