#!/usr/bin/env python3

import argparse
import math
from pathlib import Path

import yaml


def load_datum(path: Path) -> dict:
    with path.open("r", encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}
    if "datum" not in data:
        raise ValueError("datum.yaml must contain top-level 'datum'")
    return data["datum"]


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Suggest map_x/map_y updates after heading_yaw_offset_deg has been fixed."
    )
    parser.add_argument("--datum-file", required=True, help="Path to datum.yaml")
    parser.add_argument("--current-global-x", type=float, required=True, help="Current robot x in map frame")
    parser.add_argument("--current-global-y", type=float, required=True, help="Current robot y in map frame")
    parser.add_argument("--target-map-x", type=float, required=True, help="Desired robot x on the map")
    parser.add_argument("--target-map-y", type=float, required=True, help="Desired robot y on the map")
    parser.add_argument("--step", type=float, default=0.2, help="Optional rounding step in meters")
    args = parser.parse_args()

    datum_path = Path(args.datum_file).expanduser()
    datum = load_datum(datum_path)

    current_map_x = float(datum.get("map_x", 0.0))
    current_map_y = float(datum.get("map_y", 0.0))

    dx = args.target_map_x - args.current_global_x
    dy = args.target_map_y - args.current_global_y

    suggested_map_x = current_map_x + dx
    suggested_map_y = current_map_y + dy

    if args.step > 0.0:
        suggested_map_x = round(suggested_map_x / args.step) * args.step
        suggested_map_y = round(suggested_map_y / args.step) * args.step

    print(f"current_map_xy=({current_map_x:.3f}, {current_map_y:.3f})")
    print(f"current_global_xy=({args.current_global_x:.3f}, {args.current_global_y:.3f})")
    print(f"target_map_xy=({args.target_map_x:.3f}, {args.target_map_y:.3f})")
    print(f"delta_xy=({dx:.3f}, {dy:.3f})")
    print(f"suggested_map_xy=({suggested_map_x:.3f}, {suggested_map_y:.3f})")
    print("next_step=写回 datum.yaml 的 map_x/map_y 后，执行 set_map_gnss_datum.py 并复测位置重合度。")


if __name__ == "__main__":
    main()
