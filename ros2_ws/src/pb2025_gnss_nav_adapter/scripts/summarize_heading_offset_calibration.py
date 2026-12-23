#!/usr/bin/env python3

import argparse
import json
import statistics
from pathlib import Path
from typing import Any, Optional


def load_json(path: Path) -> dict[str, Any]:
    with path.open("r", encoding="utf-8") as f:
        return json.load(f)


def pick_stationary_candidate(report: dict[str, Any]) -> Optional[dict[str, Any]]:
    stages = report.get("completed_stages", [])
    stationary = [
        s for s in stages
        if s.get("stage") == "stationary" and s.get("suggested_heading_yaw_offset_deg") is not None
    ]
    if not stationary:
        return None
    return stationary[-1]


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Summarize multiple diagnose_heading_chain calibration reports and suggest a heading_yaw_offset_deg."
    )
    parser.add_argument("reports", nargs="+", help="JSON report paths from diagnose_heading_chain.py")
    args = parser.parse_args()

    candidates: list[dict[str, Any]] = []
    for report_path in args.reports:
        path = Path(report_path).expanduser()
        report = load_json(path)
        candidate = pick_stationary_candidate(report)
        if candidate is None:
            print(f"{path}: no stationary calibration candidate found")
            continue
        candidate = dict(candidate)
        candidate["report_path"] = str(path)
        candidates.append(candidate)

    if not candidates:
        print("No usable calibration candidates found.")
        raise SystemExit(1)

    print("Calibration candidates:")
    for candidate in candidates:
        print(
            f"- {candidate['report_path']}: "
            f"reference_heading={candidate.get('reference_heading_deg')} "
            f"suggested_offset={candidate.get('suggested_heading_yaw_offset_deg'):.1f} "
            f"offset_delta={candidate.get('offset_delta_deg'):+.1f} "
            f"ths_minus_reference={candidate.get('ths_minus_reference_heading_deg'):.1f} "
            f"heading_imu_minus_reference={candidate.get('heading_imu_minus_reference_yaw_deg'):.1f}"
        )

    suggested_values = [float(c["suggested_heading_yaw_offset_deg"]) for c in candidates]
    spread = max(suggested_values) - min(suggested_values)

    print("")
    print(f"spread_deg={spread:.1f}")

    if spread <= 5.0:
        final_offset = sum(suggested_values) / len(suggested_values)
        print(f"decision=stable_average final_heading_yaw_offset_deg={final_offset:.1f}")
        return

    if spread <= 15.0:
        final_offset = statistics.median(suggested_values)
        print(f"decision=median_after_multi_sample final_heading_yaw_offset_deg={final_offset:.1f}")
        print("note=可以接受，但建议至少补第三个方向样本后再固化。")
        return

    print("decision=unstable")
    print("note=不同参考方向给出的 offset 差异过大，先不要修改 heading_yaw_offset_deg。")
    print("note=优先检查人工摆车方向、THS 静止稳定性、以及设备原始 heading 语义。")


if __name__ == "__main__":
    main()
