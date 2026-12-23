#!/usr/bin/env python3

import argparse
import json
import math
from pathlib import Path
from typing import Any
from urllib.parse import urlencode

import pyproj
import yaml


DEFAULT_OUTPUT = (
    "src/pb2025_gnss_nav_adapter/diagnostics/map_alignment/map_picker.html"
)


def load_yaml(path: Path) -> dict[str, Any]:
    with path.open("r", encoding="utf-8") as handle:
        data = yaml.safe_load(handle) or {}
    if not isinstance(data, dict):
        raise ValueError(f"{path} must contain a YAML mapping")
    return data


def load_datum(path: Path) -> dict[str, Any]:
    data = load_yaml(path)
    if "datum" not in data:
        raise ValueError("datum file must contain top-level 'datum'")
    return data["datum"]


def load_wms(path: Path) -> dict[str, Any]:
    data = load_yaml(path)
    if "wms_map" not in data:
        raise ValueError("wms file must contain top-level 'wms_map'")
    return data["wms_map"]


def as_float(value: Any, name: str) -> float:
    try:
        return float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{name} must be numeric") from exc


def build_wms_image_url(wms: dict[str, Any], width: int, height: int) -> str:
    bounds = wms["bounds"]
    params = {
        "SERVICE": "WMS",
        "VERSION": "1.1.1",
        "REQUEST": "GetMap",
        "LAYERS": wms["layer"],
        "STYLES": "",
        "SRS": wms["crs"],
        "BBOX": ",".join(
            str(bounds[key])
            for key in ("min_x", "min_y", "max_x", "max_y")
        ),
        "WIDTH": str(width),
        "HEIGHT": str(height),
        "FORMAT": "image/png",
        "TRANSPARENT": "false",
    }
    return f"{wms['url']}?{urlencode(params)}"


def compute_context(
    datum_file: Path,
    wms_file: Path,
    image_width: int,
) -> dict[str, Any]:
    datum = load_datum(datum_file)
    wms = load_wms(wms_file)
    bounds = wms["bounds"]

    min_x = as_float(bounds["min_x"], "wms_map.bounds.min_x")
    min_y = as_float(bounds["min_y"], "wms_map.bounds.min_y")
    max_x = as_float(bounds["max_x"], "wms_map.bounds.max_x")
    max_y = as_float(bounds["max_y"], "wms_map.bounds.max_y")
    if max_x <= min_x or max_y <= min_y:
        raise ValueError("wms_map.bounds must define a positive area")

    aspect = (max_y - min_y) / (max_x - min_x)
    image_height = max(1, int(round(image_width * aspect)))

    map_crs = str(datum.get("map_crs", wms.get("crs", "EPSG:32651")))
    transformer = pyproj.Transformer.from_crs("EPSG:4326", map_crs, always_xy=True)
    datum_lon = as_float(datum["longitude"], "datum.longitude")
    datum_lat = as_float(datum["latitude"], "datum.latitude")
    datum_proj_x, datum_proj_y = transformer.transform(datum_lon, datum_lat)

    map_x = as_float(datum["map_x"], "datum.map_x")
    map_y = as_float(datum["map_y"], "datum.map_y")
    yaw_deg = as_float(datum.get("yaw_deg", 0.0), "datum.yaw_deg")
    map_yaw_deg = as_float(datum.get("map_yaw_deg", 0.0), "datum.map_yaw_deg")
    effective_yaw_deg = map_yaw_deg - yaw_deg

    return {
        "datum_file": str(datum_file),
        "wms_file": str(wms_file),
        "wms": {
            "url": wms["url"],
            "layer": wms["layer"],
            "crs": wms["crs"],
            "bounds": {
                "min_x": min_x,
                "min_y": min_y,
                "max_x": max_x,
                "max_y": max_y,
            },
            "image_url": build_wms_image_url(wms, image_width, image_height),
            "image_width": image_width,
            "image_height": image_height,
        },
        "datum": {
            "latitude": datum_lat,
            "longitude": datum_lon,
            "map_crs": map_crs,
            "proj_x": datum_proj_x,
            "proj_y": datum_proj_y,
            "map_x": map_x,
            "map_y": map_y,
            "yaw_deg": yaw_deg,
            "map_yaw_deg": map_yaw_deg,
            "effective_yaw_deg": effective_yaw_deg,
        },
    }


def html_document(context: dict[str, Any]) -> str:
    context_json = json.dumps(context, ensure_ascii=False, indent=2)
    return HTML_TEMPLATE.replace("__CONTEXT_JSON__", context_json)


HTML_TEMPLATE = r"""<!doctype html>
<html lang="zh-CN">
<head>
  <meta charset="utf-8">
  <title>PB2025 WMS Map Picker</title>
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <style>
    :root {
      color-scheme: light;
      --bg: #f5f7fa;
      --panel: #ffffff;
      --ink: #1f2933;
      --muted: #66788a;
      --line: #d9e2ec;
      --accent: #0f766e;
      --danger: #b42318;
      --code: #111827;
    }
    body {
      margin: 0;
      font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif;
      background: var(--bg);
      color: var(--ink);
    }
    header {
      padding: 16px 20px;
      background: #102a43;
      color: #f8fafc;
    }
    header h1 {
      margin: 0 0 6px;
      font-size: 20px;
      font-weight: 650;
    }
    header p {
      margin: 0;
      color: #bcccdc;
      font-size: 13px;
    }
    main {
      display: grid;
      grid-template-columns: minmax(420px, 1fr) 420px;
      gap: 14px;
      padding: 14px;
    }
    .panel {
      background: var(--panel);
      border: 1px solid var(--line);
      border-radius: 6px;
      overflow: hidden;
    }
    .map-wrap {
      position: relative;
      line-height: 0;
      cursor: crosshair;
      user-select: none;
    }
    #mapImage {
      display: block;
      width: 100%;
      height: auto;
      background: #e5e7eb;
    }
    .marker {
      position: absolute;
      width: 18px;
      height: 18px;
      margin: -9px 0 0 -9px;
      border: 2px solid #fff;
      border-radius: 50%;
      box-shadow: 0 1px 5px rgba(0, 0, 0, 0.45);
      color: #fff;
      font-size: 11px;
      line-height: 18px;
      text-align: center;
      font-weight: 700;
    }
    .marker.a { background: #2563eb; }
    .marker.b { background: #dc2626; }
    .toolbar {
      display: flex;
      align-items: center;
      gap: 8px;
      padding: 10px;
      border-bottom: 1px solid var(--line);
      background: #f8fafc;
    }
    button {
      border: 1px solid var(--line);
      background: #fff;
      border-radius: 5px;
      padding: 7px 10px;
      color: var(--ink);
      cursor: pointer;
      font-size: 13px;
    }
    button.active {
      background: var(--accent);
      color: #fff;
      border-color: var(--accent);
    }
    button:disabled {
      opacity: 0.5;
      cursor: not-allowed;
    }
    .side {
      padding: 14px;
    }
    h2 {
      margin: 0 0 10px;
      font-size: 16px;
    }
    h3 {
      margin: 16px 0 8px;
      font-size: 14px;
    }
    table {
      width: 100%;
      border-collapse: collapse;
      font-size: 13px;
    }
    th, td {
      padding: 6px 4px;
      border-bottom: 1px solid var(--line);
      text-align: left;
      vertical-align: top;
    }
    th {
      color: var(--muted);
      font-weight: 600;
      width: 38%;
    }
    code, pre {
      font-family: "SFMono-Regular", Consolas, "Liberation Mono", monospace;
    }
    pre {
      white-space: pre-wrap;
      word-break: break-word;
      background: #0b1220;
      color: #dbeafe;
      border-radius: 6px;
      padding: 10px;
      font-size: 12px;
      line-height: 1.45;
      max-height: 340px;
      overflow: auto;
    }
    .hint {
      color: var(--muted);
      font-size: 12px;
      line-height: 1.5;
    }
    .warn {
      color: var(--danger);
      font-size: 12px;
      line-height: 1.5;
    }
    .copy-row {
      display: flex;
      gap: 8px;
      align-items: center;
      margin: 8px 0;
    }
    .copy-row button {
      flex: 0 0 auto;
    }
    @media (max-width: 980px) {
      main {
        grid-template-columns: 1fr;
      }
    }
  </style>
</head>
<body>
  <header>
    <h1>PB2025 WMS Map Picker</h1>
    <p>点击卫星图选择 A/B 点，得到对应 ROS map 坐标和 A->B heading。</p>
  </header>

  <main>
    <section class="panel">
      <div class="toolbar">
        <button id="modeA" class="active" type="button">Set A</button>
        <button id="modeB" type="button">Set B</button>
        <button id="clear" type="button">Clear</button>
        <span class="hint">当前模式：<strong id="modeLabel">A</strong></span>
      </div>
      <div id="mapWrap" class="map-wrap">
        <img id="mapImage" alt="WMS map">
        <div id="markerA" class="marker a" style="display:none">A</div>
        <div id="markerB" class="marker b" style="display:none">B</div>
      </div>
    </section>

    <aside class="panel side">
      <h2>取点结果</h2>
      <p class="hint">ROS map 坐标由 WMS EPSG 坐标、datum 投影点和 datum.yaml 中的 map_x/map_y/map_yaw_deg 计算得到。</p>

      <h3>当前配置</h3>
      <table>
        <tbody id="configTable"></tbody>
      </table>

      <h3>A 点</h3>
      <table><tbody id="pointATable"></tbody></table>

      <h3>B 点</h3>
      <table><tbody id="pointBTable"></tbody></table>

      <h3>A -> B</h3>
      <table><tbody id="headingTable"></tbody></table>

      <div class="copy-row">
        <button id="copyJson" type="button">Copy JSON</button>
        <button id="copyCommands" type="button">Copy Commands</button>
      </div>
      <pre id="output"></pre>
      <p class="warn">本页面只给标定输入和建议，不会修改 datum.yaml。写回前请确认 A/B 点和实车位置一致。</p>
    </aside>
  </main>

  <script>
    const context = __CONTEXT_JSON__;
    const state = {
      mode: "A",
      A: null,
      B: null,
    };

    const mapImage = document.getElementById("mapImage");
    const mapWrap = document.getElementById("mapWrap");
    const markerA = document.getElementById("markerA");
    const markerB = document.getElementById("markerB");
    const modeA = document.getElementById("modeA");
    const modeB = document.getElementById("modeB");
    const modeLabel = document.getElementById("modeLabel");
    const output = document.getElementById("output");

    mapImage.src = context.wms.image_url;

    function rad(deg) {
      return deg * Math.PI / 180.0;
    }

    function fmt(value, digits = 3) {
      if (value === null || value === undefined || Number.isNaN(value)) {
        return "-";
      }
      return Number(value).toFixed(digits);
    }

    function row(name, value) {
      return `<tr><th>${name}</th><td>${value}</td></tr>`;
    }

    function wmsToRos(wmsX, wmsY) {
      const d = context.datum;
      const yaw = rad(d.effective_yaw_deg);
      const dx = wmsX - d.proj_x;
      const dy = wmsY - d.proj_y;
      return {
        x: d.map_x + Math.cos(yaw) * dx - Math.sin(yaw) * dy,
        y: d.map_y + Math.sin(yaw) * dx + Math.cos(yaw) * dy,
      };
    }

    function clickToPoint(event) {
      const rect = mapImage.getBoundingClientRect();
      const px = event.clientX - rect.left;
      const py = event.clientY - rect.top;
      const xRatio = Math.min(1, Math.max(0, px / rect.width));
      const yRatio = Math.min(1, Math.max(0, py / rect.height));
      const b = context.wms.bounds;
      const wmsX = b.min_x + xRatio * (b.max_x - b.min_x);
      const wmsY = b.max_y - yRatio * (b.max_y - b.min_y);
      const ros = wmsToRos(wmsX, wmsY);
      return {
        pixel_x_ratio: xRatio,
        pixel_y_ratio: yRatio,
        wms_x: wmsX,
        wms_y: wmsY,
        map_x: ros.x,
        map_y: ros.y,
      };
    }

    function headingAB() {
      if (!state.A || !state.B) {
        return null;
      }
      const mapDx = state.B.map_x - state.A.map_x;
      const mapDy = state.B.map_y - state.A.map_y;
      const mapDistance = Math.hypot(mapDx, mapDy);
      const wmsDx = state.B.wms_x - state.A.wms_x;
      const wmsDy = state.B.wms_y - state.A.wms_y;
      const wmsDistance = Math.hypot(wmsDx, wmsDy);
      if (mapDistance < 1e-6 || wmsDistance < 1e-6) {
        return null;
      }
      return {
        map_dx: mapDx,
        map_dy: mapDy,
        map_distance: mapDistance,
        current_map_heading_deg: Math.atan2(mapDy, mapDx) * 180.0 / Math.PI,
        wms_dx: wmsDx,
        wms_dy: wmsDy,
        wms_distance: wmsDistance,
        wms_heading_deg: Math.atan2(wmsDy, wmsDx) * 180.0 / Math.PI,
        recommended_calibrate_target_heading_deg: Math.atan2(wmsDy, wmsDx) * 180.0 / Math.PI,
      };
    }

    function setMode(mode) {
      state.mode = mode;
      modeA.classList.toggle("active", mode === "A");
      modeB.classList.toggle("active", mode === "B");
      modeLabel.textContent = mode;
    }

    function updateMarker(marker, point) {
      if (!point) {
        marker.style.display = "none";
        return;
      }
      marker.style.display = "block";
      marker.style.left = `${point.pixel_x_ratio * 100}%`;
      marker.style.top = `${point.pixel_y_ratio * 100}%`;
    }

    function pointRows(point) {
      if (!point) {
        return row("status", "not selected");
      }
      return [
        row("wms_x", fmt(point.wms_x)),
        row("wms_y", fmt(point.wms_y)),
        row("map_x", fmt(point.map_x)),
        row("map_y", fmt(point.map_y)),
      ].join("");
    }

    function commands() {
      const h = headingAB();
      const a = state.A;
      const lines = [];
      lines.push("cd /home/tom/Downloads/ros2_ws");
      lines.push("source /opt/ros/humble/setup.bash");
      lines.push("source install/setup.bash");
      lines.push("");
      lines.push("# 1) Put robot at point A, then read current /odometry/gps_map:");
      lines.push("ros2 topic echo /odometry/gps_map --once");
      lines.push("ros2 run tf2_ros tf2_echo map base_footprint");
      lines.push("ros2 run tf2_ros tf2_echo map odom");
      lines.push("");
      if (a) {
        lines.push("# 2) Replace CURRENT_X/CURRENT_Y with /odometry/gps_map position at A:");
        lines.push("ros2 run pb2025_gnss_nav_adapter suggest_map_xy_adjustment.py \\");
        lines.push("  --datum-file src/pb2025_gnss_nav_adapter/config/datum.yaml \\");
        lines.push("  --current-global-x CURRENT_X \\");
        lines.push("  --current-global-y CURRENT_Y \\");
        lines.push(`  --target-map-x ${a.map_x.toFixed(3)} \\`);
        lines.push(`  --target-map-y ${a.map_y.toFixed(3)}`);
      } else {
        lines.push("# 2) Select point A to generate suggest_map_xy_adjustment.py command.");
      }
      lines.push("");
      if (h) {
        lines.push("# 3) Drive straight from A toward B, then stop calibrate_map_yaw.py with Ctrl+C:");
        lines.push("#    The target heading below uses the WMS/EPSG direction, not the current datum-rotated map heading.");
        lines.push("ros2 run pb2025_gnss_nav_adapter calibrate_map_yaw.py \\");
        lines.push("  --datum-file src/pb2025_gnss_nav_adapter/config/datum.yaml \\");
        lines.push(`  --target-map-heading-deg ${h.recommended_calibrate_target_heading_deg.toFixed(3)}`);
      } else {
        lines.push("# 3) Select A and B to generate calibrate_map_yaw.py command.");
      }
      lines.push("");
      lines.push("# 4) After writing suggested datum.yaml values, restart navigation and verify again.");
      return lines.join("\n");
    }

    function resultJson() {
      const h = headingAB();
      return {
        generated_from: "PB2025 WMS Map Picker",
        datum_file: context.datum_file,
        wms_file: context.wms_file,
        datum: context.datum,
        point_A: state.A,
        point_B: state.B,
        heading: h,
      };
    }

    function render() {
      updateMarker(markerA, state.A);
      updateMarker(markerB, state.B);

      document.getElementById("configTable").innerHTML = [
        row("wms_crs", context.wms.crs),
        row("datum_proj_x", fmt(context.datum.proj_x)),
        row("datum_proj_y", fmt(context.datum.proj_y)),
        row("map_x", fmt(context.datum.map_x)),
        row("map_y", fmt(context.datum.map_y)),
        row("map_yaw_deg", fmt(context.datum.map_yaw_deg)),
        row("yaw_deg", fmt(context.datum.yaw_deg)),
        row("effective_yaw", fmt(context.datum.effective_yaw_deg)),
      ].join("");
      document.getElementById("pointATable").innerHTML = pointRows(state.A);
      document.getElementById("pointBTable").innerHTML = pointRows(state.B);

      const h = headingAB();
      document.getElementById("headingTable").innerHTML = h ? [
        row("wms_distance_m", fmt(h.wms_distance)),
        row("wms_heading_deg", fmt(h.wms_heading_deg)),
        row("current_map_distance_m", fmt(h.map_distance)),
        row("current_map_heading_deg", fmt(h.current_map_heading_deg)),
        row("calibrate_target_heading_deg", fmt(h.recommended_calibrate_target_heading_deg)),
      ].join("") : row("status", "select A and B");

      output.textContent = JSON.stringify(resultJson(), null, 2) + "\n\n" + commands();
    }

    mapWrap.addEventListener("click", (event) => {
      const point = clickToPoint(event);
      if (state.mode === "A") {
        state.A = point;
        setMode("B");
      } else {
        state.B = point;
      }
      render();
    });
    modeA.addEventListener("click", () => setMode("A"));
    modeB.addEventListener("click", () => setMode("B"));
    document.getElementById("clear").addEventListener("click", () => {
      state.A = null;
      state.B = null;
      setMode("A");
      render();
    });
    document.getElementById("copyJson").addEventListener("click", () => {
      navigator.clipboard.writeText(JSON.stringify(resultJson(), null, 2));
    });
    document.getElementById("copyCommands").addEventListener("click", () => {
      navigator.clipboard.writeText(commands());
    });

    render();
  </script>
</body>
</html>
"""


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Generate a local WMS map picker that converts clicked WMS points to ROS map coordinates."
    )
    parser.add_argument(
        "--datum-file",
        default="src/pb2025_gnss_nav_adapter/config/datum.yaml",
        help="Path to datum.yaml",
    )
    parser.add_argument(
        "--wms-file",
        default="src/pb2025_gnss_nav_adapter/config/wms_map.yaml",
        help="Path to wms_map.yaml",
    )
    parser.add_argument(
        "--output",
        default=DEFAULT_OUTPUT,
        help="Output HTML path",
    )
    parser.add_argument(
        "--image-width",
        type=int,
        default=1600,
        help="WMS GetMap image width in pixels",
    )
    args = parser.parse_args()

    if args.image_width <= 0:
        raise ValueError("--image-width must be positive")

    datum_file = Path(args.datum_file).expanduser()
    wms_file = Path(args.wms_file).expanduser()
    output = Path(args.output).expanduser()

    context = compute_context(datum_file, wms_file, args.image_width)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(html_document(context), encoding="utf-8")
    print(f"wrote {output}")
    print(f"open with: xdg-open {output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
