#!/usr/bin/env python3

import argparse
import json
from pathlib import Path
from typing import Any, Optional


def load_report(path: Path) -> dict[str, Any]:
    with path.open("r", encoding="utf-8") as f:
        return json.load(f)


def fmt(value: Optional[float], precision: int = 3) -> str:
    if value is None:
        return "na"
    return f"{value:.{precision}f}"


def selected_summary(report: dict[str, Any]) -> dict[str, Any]:
    summary = report.get("selected_summary")
    if isinstance(summary, dict):
        return summary
    return report


def numeric(value: Any) -> float:
    if value is None:
        return float("inf")
    return float(value)


def row_from_report(path: Path) -> dict[str, Any]:
    report = load_report(path)
    summary = selected_summary(report)
    return {
        "run_name": report.get("run_name") or report.get("run_label") or path.stem,
        "diag_mode": report.get("diag_mode") or summary.get("diag_mode") or "na",
        "heading_yaw_offset_deg": report.get("heading_yaw_offset_deg", summary.get("heading_yaw_offset_deg")),
        "navsat_odom_source": report.get("navsat_odom_source") or summary.get("navsat_odom_source") or "na",
        "total_gps_drift_m": summary.get("total_gps_drift_m"),
        "total_odometry_gps_drift_m": summary.get("total_odometry_gps_drift_m"),
        "total_global_drift_m": summary.get("total_global_drift_m"),
        "total_map_odom_drift_m": summary.get("total_map_odom_drift_m"),
        "avg_map_odom_step_abs_xy": summary.get("avg_map_odom_step_abs_xy"),
        "heading_global_dyaw_deg": summary.get("heading_global_dyaw_deg"),
        "local_twist_abs_mean_vx": summary.get("local_twist_abs_mean_vx"),
        "local_twist_abs_mean_vy": summary.get("local_twist_abs_mean_vy"),
        "local_twist_abs_mean_wz": summary.get("local_twist_abs_mean_wz"),
        "conclusion": report.get("conclusion") or summary.get("conclusion") or (report.get("conclusions") or ["na"])[0],
    }


def sort_key(row: dict[str, Any]) -> tuple[float, float, float]:
    return (
        numeric(row.get("total_map_odom_drift_m")),
        numeric(row.get("total_global_drift_m")),
        numeric(row.get("total_odometry_gps_drift_m")),
    )


def baseline_delta(a: Optional[float], b: Optional[float], ratio_threshold: float = 0.3, abs_threshold: float = 0.5) -> bool:
    if a is None or b is None:
        return False
    return abs(float(a) - float(b)) >= abs_threshold and abs(float(a) - float(b)) / max(abs(float(a)), abs(float(b)), 1e-9) >= ratio_threshold


def significantly_worse(candidate: Optional[float], baseline: Optional[float]) -> bool:
    if candidate is None or baseline is None:
        return False
    return float(candidate) > float(baseline) and baseline_delta(candidate, baseline)


def comparison_conclusions(rows: list[dict[str, Any]]) -> list[str]:
    by_name = {str(row["run_name"]): row for row in rows}
    conclusions: list[str] = []

    def find(prefix: str) -> Optional[dict[str, Any]]:
        for row in rows:
            name = str(row["run_name"])
            if name.startswith(prefix) or f"_{prefix.lower()}_" in name.lower():
                return row
        return None

    a = find("A")
    b = find("B")
    c = find("C")
    d = find("D")
    e = find("E")
    del by_name, e

    if a and c and significantly_worse(c.get("total_global_drift_m"), a.get("total_global_drift_m")):
        conclusions.append("local_velocity_injection_causes_drift")
    if a and d and significantly_worse(d.get("total_global_drift_m"), a.get("total_global_drift_m")):
        conclusions.append("absolute_heading_injection_causes_drift")
    if a and b and baseline_delta(a.get("total_odometry_gps_drift_m"), b.get("total_odometry_gps_drift_m")):
        conclusions.append("heading_affects_navsat_geometry")
    return conclusions


def write_markdown(path: Path, rows: list[dict[str, Any]]) -> None:
    lines = [
        "# GNSS Drift Comparison",
        "",
        "| run_name | diag_mode | heading_yaw_offset_deg | navsat_odom_source | total_gps_drift_m | total_odometry_gps_drift_m | total_global_drift_m | total_map_odom_drift_m | avg_map_odom_step_abs_xy | heading_global_dyaw_deg | local_twist_abs_mean_vx | local_twist_abs_mean_vy | local_twist_abs_mean_wz | conclusion |",
        "|---|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|",
    ]

    for row in sorted(rows, key=sort_key):
        lines.append(
            "| "
            f"{row['run_name']} | {row['diag_mode']} | {fmt(row['heading_yaw_offset_deg'])} | {row['navsat_odom_source']} | "
            f"{fmt(row['total_gps_drift_m'])} | {fmt(row['total_odometry_gps_drift_m'])} | {fmt(row['total_global_drift_m'])} | {fmt(row['total_map_odom_drift_m'])} | "
            f"{fmt(row['avg_map_odom_step_abs_xy'])} | {fmt(row['heading_global_dyaw_deg'])} | "
            f"{fmt(row['local_twist_abs_mean_vx'])} | {fmt(row['local_twist_abs_mean_vy'])} | {fmt(row['local_twist_abs_mean_wz'])} | "
            f"{row['conclusion']} |"
        )

    notes = comparison_conclusions(rows)
    if notes:
        lines.extend(["", "## Comparison Conclusions", ""])
        for note in notes:
            lines.append(f"- `{note}`")

    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Compare multiple GNSS slow-drift experiment reports and rank stability."
    )
    parser.add_argument("reports", nargs="+", help="JSON reports from analyze_global_drift.py")
    parser.add_argument("--output-md", default="diagnostics/reports/gnss_drift_compare.md")
    args = parser.parse_args()

    rows: list[dict[str, Any]] = []
    for report_path in args.reports:
        path = Path(report_path).expanduser()
        rows.append(row_from_report(path))

    write_markdown(Path(args.output_md).expanduser(), rows)
    print(Path(args.output_md).expanduser())


if __name__ == "__main__":
    main()
