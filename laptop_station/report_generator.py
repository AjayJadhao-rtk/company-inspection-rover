"""
Generates an executive-grade, self-contained HTML Company Inspection Report
with architectural 2D SLAM floorplan, mission KPIs, automated engineering
recommendations, and numbered photographic evidence.
"""

from __future__ import annotations

import base64
import html
import os
from datetime import datetime
from typing import List, Optional

from vision_inspector import DetectionEvent


def _b64_image(path: str) -> str:
    if not path or not os.path.exists(path):
        return ""
    with open(path, "rb") as f:
        return base64.b64encode(f.read()).decode("ascii")


def generate_inspection_report(
    output_dir: str,
    map_png_bytes: bytes,
    events: List[DetectionEvent],
    area_m2: float,
    distance_m: float,
    scan_count: int,
    min_clearance_m: Optional[float],
    mission_seconds: float,
    detector_name: str,
    company_name: str = "Company Facility Inspection",
) -> str:
    os.makedirs(output_dir, exist_ok=True)
    now = datetime.now()
    now_str = now.strftime("%Y-%m-%d_%H-%M-%S")
    readable_ts = now.strftime("%Y-%m-%d %H:%M:%S")
    report_id = f"INSP-{now.strftime('%Y%m%d-%H%M%S')}"
    out_path = os.path.join(output_dir, f"inspection_report_{now_str}.html")

    map_b64 = base64.b64encode(map_png_bytes).decode("ascii") if map_png_bytes else ""

    people_count = sum(1 for e in events if e.category == "Person")
    machine_count = sum(1 for e in events if e.category == "Machine")
    alert_count = sum(1 for e in events if e.category == "Safety Alert")
    object_count = sum(1 for e in events if e.category == "Object")

    if alert_count >= 3 or (min_clearance_m is not None and min_clearance_m < 0.30):
        status_label = "HAZARD / BLOCKAGE DETECTED"
        status_cls = "status-danger"
    elif alert_count > 0:
        status_label = "ATTENTION RECOMMENDED"
        status_cls = "status-warn"
    else:
        status_label = "FACILITY CLEAR — PASS"
        status_cls = "status-pass"

    # Build executive findings & actionable recommendations
    recommendations: List[str] = []
    if area_m2 < 4.0:
        recommendations.append(
            f"Limited scan coverage ({area_m2:.1f} m²). Run Auto-Explore or drive a full perimeter loop for complete facility coverage."
        )
    else:
        recommendations.append(
            f"Successfully mapped {area_m2:.1f} m² across {scan_count} LiDAR sweeps ({distance_m:.2f} m total rover patrol distance)."
        )

    ultra_alerts = [e for e in events if e.category == "Safety Alert" and "Ultrasonic" in e.label]
    if alert_count > 0:
        alert_coords = ", ".join(f"({e.pose_x:.1f}, {e.pose_y:.1f})m" for e in events if e.category == "Safety Alert")[:140]
        recommendations.append(
            f"{alert_count} tight-clearance / blocked-aisle alert(s) recorded near {alert_coords}. Inspect aisles to maintain ≥ 0.60 m emergency clearance."
        )
        if ultra_alerts:
            recommendations.append(
                f"HC-SR04 ultrasonic sensor flagged {len(ultra_alerts)} low or transparent/glass barrier alert(s) below LiDAR height — verify aisle floor/glass hazards."
            )
    else:
        recommendations.append("No aisle obstructions or critical LiDAR/Ultrasonic clearance violations (< 0.42 m / 0.30 m) were observed along the patrolled path.")

    if machine_count > 0:
        labels = sorted({e.label for e in events if e.category == "Machine"})
        recommendations.append(
            f"Logged {machine_count} machine/equipment observation(s) ({', '.join(labels)}). Review attached visual snapshots for panel/housing condition."
        )
    else:
        recommendations.append(
            f"No dedicated machinery labels triggered under {detector_name}. For industrial equipment classification, enable YOLOv8n (`pip install ultralytics`) and point the Realme 5s camera toward target units."
        )

    if people_count > 0:
        recommendations.append(
            f"Observed {people_count} personnel presence event(s) inside the inspection zone; verify PPE and safe working distances around active equipment."
        )

    rec_html = "\n".join(f"<li>{html.escape(r)}</li>" for r in recommendations)

    rows_html = []
    for idx, ev in enumerate(events, start=1):
        snap_b64 = _b64_image(ev.snapshot_path or "")
        snap_cell = (
            f'<img src="data:image/jpeg;base64,{snap_b64}" class="thumb" alt="snapshot"/>'
            if snap_b64
            else '<span class="muted">No image</span>'
        )
        badge_cls = (
            "badge-person" if ev.category == "Person"
            else "badge-machine" if ev.category == "Machine"
            else "badge-alert" if ev.category == "Safety Alert"
            else "badge-object"
        )
        sev_txt = "HIGH" if ev.category == "Safety Alert" else "INFO"
        sev_cls = "sev-high" if ev.category == "Safety Alert" else "sev-info"
        dist_txt = f"{ev.front_dist_m:.2f} m" if ev.front_dist_m is not None else "—"
        rows_html.append(
            f"""
            <tr>
              <td><span class="pin-num">{idx}</span></td>
              <td>{html.escape(ev.timestamp)}</td>
              <td><span class="badge {badge_cls}">{html.escape(ev.category)}</span></td>
              <td><strong>{html.escape(ev.label)}</strong><div class="sub">Confidence: {int(ev.confidence * 100)}%</div></td>
              <td>({ev.pose_x:.2f}, {ev.pose_y:.2f}) m</td>
              <td>{dist_txt}</td>
              <td><span class="{sev_cls}">{sev_txt}</span></td>
              <td>{snap_cell}</td>
            </tr>
            """
        )

    table_body = "\n".join(rows_html) if rows_html else (
        '<tr><td colspan="8" class="muted" style="text-align:center;padding:20px;">No anomalies, personnel, or machinery events logged during this run.</td></tr>'
    )

    min_clr_txt = f"{min_clearance_m:.2f} m" if min_clearance_m is not None else "—"
    mins = int(mission_seconds // 60)
    secs = int(mission_seconds % 60)
    dur_txt = f"{mins}m {secs:02d}s"

    doc = f"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8"/>
<title>{html.escape(company_name)} - Inspection Report ({report_id})</title>
<style>
  * {{ box-sizing: border-box; }}
  body {{ font-family: 'Segoe UI', system-ui, -apple-system, sans-serif; margin: 0; padding: 28px; background: #eef2f7; color: #0f172a; }}
  .container {{ max-width: 1120px; margin: 0 auto; background: #ffffff; padding: 36px; border-radius: 14px; box-shadow: 0 8px 30px rgba(15,23,42,0.08); }}
  .topbar {{ display: flex; justify-content: space-between; align-items: flex-start; gap: 16px; border-bottom: 3px solid #0f172a; padding-bottom: 18px; margin-bottom: 24px; }}
  .brand {{ font-size: 11px; text-transform: uppercase; letter-spacing: 0.12em; color: #2563eb; font-weight: 700; margin-bottom: 4px; }}
  h1 {{ margin: 0; font-size: 26px; color: #0f172a; }}
  .subtitle {{ color: #475569; margin-top: 4px; font-size: 14px; }}
  .meta {{ text-align: right; font-size: 12.5px; color: #475569; line-height: 1.6; }}
  .status-pill {{ display: inline-block; padding: 5px 12px; border-radius: 999px; font-size: 12px; font-weight: 700; letter-spacing: 0.04em; margin-bottom: 6px; }}
  .status-pass {{ background: #dcfce7; color: #166534; border: 1px solid #86efac; }}
  .status-warn {{ background: #fef3c7; color: #92400e; border: 1px solid #fcd34d; }}
  .status-danger {{ background: #fee2e2; color: #991b1b; border: 1px solid #fca5a5; }}
  .print-btn {{ margin-top: 8px; background: #1d4ed8; color: #fff; border: none; padding: 8px 16px; border-radius: 6px; cursor: pointer; font-weight: 600; font-size: 12.5px; }}
  .cards {{ display: grid; grid-template-columns: repeat(6, 1fr); gap: 12px; margin-bottom: 26px; }}
  .card {{ background: #f8fafc; border: 1px solid #e2e8f0; border-top: 3px solid #2563eb; border-radius: 8px; padding: 12px 10px; text-align: center; }}
  .card .val {{ font-size: 22px; font-weight: 800; color: #0f172a; }}
  .card .lbl {{ font-size: 11px; color: #64748b; text-transform: uppercase; letter-spacing: 0.04em; margin-top: 4px; }}
  h2 {{ font-size: 16px; text-transform: uppercase; letter-spacing: 0.05em; color: #1e293b; border-left: 4px solid #2563eb; padding-left: 10px; margin: 26px 0 12px; }}
  .summary-box {{ background: #f8fafc; border: 1px solid #e2e8f0; border-radius: 10px; padding: 14px 20px; }}
  .summary-box ul {{ margin: 6px 0; padding-left: 20px; line-height: 1.7; font-size: 13.5px; color: #334155; }}
  .spec-grid {{ display: grid; grid-template-columns: repeat(4, 1fr); gap: 10px; margin-top: 12px; font-size: 12px; color: #475569; background: #fff; padding: 10px 14px; border-radius: 8px; border: 1px solid #e2e8f0; }}
  .map-box {{ text-align: center; background: #0f172a; border-radius: 10px; padding: 18px; border: 1px solid #1e293b; }}
  .map-box img {{ max-width: 620px; width: 100%; border-radius: 6px; }}
  .legend {{ color: #cbd5e1; font-size: 12px; margin-top: 10px; }}
  table {{ width: 100%; border-collapse: collapse; font-size: 13px; margin-top: 8px; }}
  th, td {{ border-bottom: 1px solid #e2e8f0; padding: 10px 8px; text-align: left; vertical-align: middle; }}
  th {{ background: #f1f5f9; color: #334155; font-weight: 700; font-size: 12px; text-transform: uppercase; }}
  .sub {{ font-size: 11px; color: #64748b; margin-top: 2px; }}
  .pin-num {{ display: inline-flex; align-items: center; justify-content: center; width: 24px; height: 24px; border-radius: 999px; background: #0f172a; color: #fff; font-weight: 700; font-size: 12px; }}
  .thumb {{ width: 140px; border-radius: 6px; border: 1px solid #cbd5e1; }}
  .badge {{ padding: 3px 9px; border-radius: 999px; font-size: 11px; font-weight: 700; }}
  .badge-person {{ background: #ffedd5; color: #c2410c; }}
  .badge-machine {{ background: #dcfce7; color: #15803d; }}
  .badge-alert {{ background: #fee2e2; color: #b91c1c; }}
  .badge-object {{ background: #e0f2fe; color: #0369a1; }}
  .sev-high {{ color: #dc2626; font-weight: 700; font-size: 11.5px; }}
  .sev-info {{ color: #475569; font-weight: 600; font-size: 11.5px; }}
  .muted {{ color: #94a3b8; }}
  .footer {{ margin-top: 28px; padding-top: 14px; border-top: 1px solid #e2e8f0; font-size: 11.5px; color: #64748b; display: flex; justify-content: space-between; }}
  @media print {{
    .print-btn {{ display: none; }}
    body {{ margin: 0; padding: 0; background: #fff; }}
    .container {{ box-shadow: none; padding: 18px; }}
    .cards {{ grid-template-columns: repeat(3, 1fr); }}
  }}
</style>
</head>
<body>
<div class="container">
  <div class="topbar">
    <div>
      <div class="brand">Autonomous Industrial Rover Audit</div>
      <h1>{html.escape(company_name)}</h1>
      <div class="subtitle">2D LiDAR Facility Mapping, Obstacle Clearance &amp; Visual Inspection Report</div>
    </div>
    <div class="meta">
      <div><span class="status-pill {status_cls}">{status_label}</span></div>
      <div><strong>Report ID:</strong> {report_id}</div>
      <div><strong>Generated:</strong> {html.escape(readable_ts)}</div>
      <div><button class="print-btn" onclick="window.print()">Print / Save as PDF</button></div>
    </div>
  </div>

  <div class="cards">
    <div class="card"><div class="val">{area_m2:.1f} m²</div><div class="lbl">Area Mapped</div></div>
    <div class="card"><div class="val">{distance_m:.2f} m</div><div class="lbl">Patrol Distance</div></div>
    <div class="card"><div class="val">{min_clr_txt}</div><div class="lbl">Min Clearance</div></div>
    <div class="card"><div class="val">{machine_count + object_count}</div><div class="lbl">Equipment / Obj</div></div>
    <div class="card"><div class="val">{people_count}</div><div class="lbl">People Seen</div></div>
    <div class="card"><div class="val">{alert_count}</div><div class="lbl">Safety Alerts</div></div>
  </div>

  <h2>1. Executive Assessment &amp; Recommendations</h2>
  <div class="summary-box">
    <ul>{rec_html}</ul>
    <div class="spec-grid">
      <div><strong>Rover Platform:</strong> Raspberry Pi 3B+ / Arduino Mega + L298N</div>
      <div><strong>LiDAR Sensor:</strong> YDLIDAR G2 (360°, 10 Hz)</div>
      <div><strong>Vision Engine:</strong> {html.escape(detector_name)} (Mobile IP Stream)</div>
      <div><strong>Mission Duration:</strong> {dur_txt} ({scan_count} scans)</div>
    </div>
  </div>

  <h2>2. 2D Architectural Facility Floorplan &amp; Rover Path</h2>
  <div class="map-box">
    {'<img src="data:image/png;base64,' + map_b64 + '" alt="2D Facility Map"/>' if map_b64 else '<p class="muted">No map captured</p>'}
    <div class="legend">Green Circle = Rover Pose | Blue Line = Patrolled Path | Numbered Pins = Logged Findings Below | Scale Bar in Meters</div>
  </div>

  <h2>3. Detailed Inspection Findings &amp; Evidence Log</h2>
  <table>
    <thead>
      <tr>
        <th>Pin</th>
        <th>Timestamp</th>
        <th>Category</th>
        <th>Finding</th>
        <th>Map Coords</th>
        <th>Clearance</th>
        <th>Severity</th>
        <th>Visual Evidence</th>
      </tr>
    </thead>
    <tbody>
      {table_body}
    </tbody>
  </table>

  <div class="footer">
    <span>Generated automatically by Company Inspection Rover Base Station</span>
    <span>{report_id} &bull; {html.escape(readable_ts)}</span>
  </div>
</div>
</body>
</html>
"""
    with open(out_path, "w", encoding="utf-8") as f:
        f.write(doc)
    return out_path
