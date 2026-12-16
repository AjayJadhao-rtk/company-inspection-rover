"""
Mobile Phone IP Webcam Inspector (People, Machines/Equipment, Safety Alerts).
Uses YOLOv8 (ultralytics) when installed, with automatic fallback to OpenCV HOG + edges.
"""

from __future__ import annotations

import logging
import os
import threading
import time
from dataclasses import dataclass
from datetime import datetime
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np

log = logging.getLogger("vision_inspector")

PERSON_CLASSES = {"person"}
MACHINE_CLASSES = {
    "laptop", "tv", "monitor", "keyboard", "mouse", "cell phone",
    "microwave", "oven", "refrigerator", "toaster", "clock",
    "printer", "scissors", "remote",
}
OBJECT_CLASSES = {"chair", "desk", "dining table", "bottle", "backpack", "suitcase", "handbag"}


@dataclass
class DetectionEvent:
    timestamp: str
    category: str       # "Person", "Machine", "Safety Alert", "Object"
    label: str
    confidence: float
    pose_x: float
    pose_y: float
    front_dist_m: Optional[float]
    snapshot_path: Optional[str]


class VisionInspector:
    """Connects to mobile phone MJPEG/RTSP stream (or simulated feed) and inspects frames."""

    def __init__(self, snapshot_dir: str, simulate: bool = False) -> None:
        self.snapshot_dir = snapshot_dir
        os.makedirs(self.snapshot_dir, exist_ok=True)
        self.simulate = simulate

        self.camera_source: str = ""
        self._cap: Optional[cv2.VideoCapture] = None
        self._lock = threading.Lock()
        self._latest_jpeg: bytes = b""
        self._running = False
        self._thread: Optional[threading.Thread] = None

        self.events: List[DetectionEvent] = []
        self._last_logged_by_label: Dict[str, float] = {}
        self.person_only_mode: bool = False
        self._person_target: Optional[Dict[str, float]] = None
        self.capture_dataset: bool = False
        self.dataset_dir: str = os.path.join(os.path.dirname(os.path.abspath(__file__)), "training_dataset", "images")
        self.dataset_count: int = 0
        self._last_dataset_ts: float = 0.0
        self._rec_writer: Optional[cv2.VideoWriter] = None
        self._rec_filename: Optional[str] = None
        self._rec_start_ts: float = 0.0
        self._rec_last_frame_ts: float = 0.0
        self.last_recording_filename: Optional[str] = None
        self._yolo = None
        self._onnx_net = None
        self._hog = None
        hog_cls = getattr(cv2, "HOGDescriptor", None)
        if hog_cls is None and hasattr(cv2, "objdetect"):
            hog_cls = getattr(cv2.objdetect, "HOGDescriptor", None)
        if hog_cls is not None:
            try:
                self._hog = hog_cls()
                self._hog.setSVMDetector(cv2.HOGDescriptor_getDefaultPeopleDetector())
            except Exception:
                self._hog = None
        self._detector_name = "OpenCV-HOG" if self._hog is not None else "OpenCV-Contour"
        self._sim_tick = 0

        # External callback supplied by server to get current (x, y, front_dist)
        self.pose_provider = lambda: (0.0, 0.0, None)
        self.marker_callback = lambda cat, label: None

        self._load_yolo()

    def _load_yolo(self) -> None:
        base_dir = os.path.dirname(os.path.abspath(__file__))
        pt_candidates = [os.path.join(base_dir, "models", "best.pt"), "best.pt", "yolov8n.pt"]
        try:
            from ultralytics import YOLO  # type: ignore

            chosen = next((p for p in pt_candidates if os.path.exists(p)), "yolov8n.pt")
            self._yolo = YOLO(chosen)
            self._detector_name = f"YOLO ({os.path.basename(chosen)})"
            log.info("Loaded detector: %s", self._detector_name)
            return
        except Exception as exc:
            log.info("YOLOv8 (.pt) not active (%s).", exc)

        onnx_candidates = [
            os.path.join(base_dir, "models", "best.onnx"),
            os.path.join(base_dir, "models", "yolov8n.onnx"),
        ]
        for onnx_path in onnx_candidates:
            if os.path.exists(onnx_path):
                try:
                    self._onnx_net = cv2.dnn.readNetFromONNX(onnx_path)
                    self._detector_name = f"ONNX ({os.path.basename(onnx_path)})"
                    log.info("Loaded OpenCV ONNX detector: %s", onnx_path)
                    return
                except Exception as exc:
                    log.warning("Failed to load ONNX model %s: %s", onnx_path, exc)

    @property
    def detector_name(self) -> str:
        return self._detector_name

    def set_camera_source(self, source: str) -> None:
        source = source.strip()
        with self._lock:
            self.camera_source = source
            if self._cap is not None:
                self._cap.release()
                self._cap = None

    def start(self) -> None:
        if self._running:
            return
        self._running = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout=2.0)
        if self._cap is not None:
            self._cap.release()
            self._cap = None

    def _generate_sim_frame(self) -> np.ndarray:
        self._sim_tick += 1
        frame = np.full((360, 640, 3), (34, 40, 50), dtype=np.uint8)
        cv2.putText(frame, "SIMULATED MOBILE CAMERA STREAM", (20, 34),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 220, 255), 2)
        # Simulated machine box
        mx = 380 + int(15 * np.sin(self._sim_tick * 0.05))
        cv2.rectangle(frame, (mx, 120), (mx + 140, 280), (90, 130, 160), -1)
        cv2.rectangle(frame, (mx, 120), (mx + 140, 280), (180, 220, 255), 2)
        cv2.putText(frame, "CNC / Machine Unit", (mx + 5, 110),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (120, 255, 160), 1)
        # Simulated person silhouette periodically
        if (self._sim_tick // 40) % 2 == 0:
            px = 120 + int(20 * np.cos(self._sim_tick * 0.08))
            cv2.circle(frame, (px, 145), 22, (200, 180, 160), -1)
            cv2.rectangle(frame, (px - 28, 170), (px + 28, 300), (60, 140, 220), -1)
            cv2.putText(frame, "Operator", (px - 32, 112),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 200, 255), 2)
        return frame

    def _classify_label(self, raw_label: str) -> str:
        low = raw_label.lower()
        if low in PERSON_CLASSES:
            return "Person"
        if low in MACHINE_CLASSES:
            return "Machine"
        return "Object"

    def _update_person_target(self, candidates: List[Tuple[int, int, int, int, float]], frame_w: int, frame_h: int) -> None:
        """Select largest confident Person box and ignore background distractions."""
        best = None
        best_area = 0.0
        frame_area = float(max(1, frame_w * frame_h))
        for x1, y1, x2, y2, conf in candidates:
            area_frac = ((x2 - x1) * (y2 - y1)) / frame_area
            if area_frac < 0.015:
                continue
            if area_frac > best_area:
                best_area = area_frac
                cx = 0.5 * (x1 + x2)
                cx_norm = (cx - 0.5 * frame_w) / (0.5 * frame_w)
                best = {
                    "cx_norm": round(max(-1.0, min(1.0, cx_norm)), 3),
                    "area_frac": round(area_frac, 4),
                    "conf": round(conf, 2),
                    "ts": time.time(),
                    "box": (x1, y1, x2, y2),
                }
        with self._lock:
            if best is not None:
                self._person_target = {k: v for k, v in best.items() if k != "box"}
        if best is not None and self.person_only_mode:
            x1, y1, x2, y2 = best["box"]
            cv2.rectangle(self._last_annotated_ref, (x1, y1), (x2, y2), (0, 215, 255), 3)
            cv2.putText(
                self._last_annotated_ref,
                f"LOCKED PERSON ({best['cx_norm']:+.2f})",
                (x1, max(20, y1 - 10)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55,
                (0, 215, 255),
                2,
            )

    def _detect_frame(self, frame: np.ndarray) -> Tuple[np.ndarray, List[Tuple[str, str, float]]]:
        annotated = frame.copy()
        self._last_annotated_ref = annotated
        h, w = annotated.shape[:2]
        findings: List[Tuple[str, str, float]] = []
        person_boxes: List[Tuple[int, int, int, int, float]] = []

        if self._yolo is not None:
            results = self._yolo.predict(annotated, imgsz=416, conf=0.50, verbose=False)
            for res in results:
                names = res.names
                for box in res.boxes:
                    cls_id = int(box.cls[0])
                    conf = float(box.conf[0])
                    raw_label = str(names.get(cls_id, cls_id))
                    cat = self._classify_label(raw_label)
                    if self.person_only_mode and cat != "Person":
                        continue
                    x1, y1, x2, y2 = map(int, box.xyxy[0].tolist())
                    if cat == "Person" and conf >= 0.55:
                        person_boxes.append((x1, y1, x2, y2, conf))
                    color = (0, 165, 255) if cat == "Person" else (60, 220, 100) if cat == "Machine" else (220, 180, 50)
                    cv2.rectangle(annotated, (x1, y1), (x2, y2), color, 2)
                    cv2.putText(
                        annotated,
                        f"{cat}: {raw_label} {conf:.2f}",
                        (x1, max(18, y1 - 8)),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.55,
                        color,
                        2,
                    )
                    findings.append((cat, raw_label, conf))
            self._update_person_target(person_boxes, w, h)
            return annotated, findings

        # Lightweight fallback: OpenCV HOG people detector with strict distraction filtering
        if self._hog is not None:
            small = cv2.resize(annotated, (480, 270))
            rects, weights = self._hog.detectMultiScale(
                small, hitThreshold=0.55, winStride=(8, 8), padding=(8, 8), scale=1.06, groupThreshold=2
            )
            sx = annotated.shape[1] / 480.0
            sy = annotated.shape[0] / 270.0
            for (x, y, bw, bh), weight in zip(rects, weights):
                conf = float(min(0.99, max(0.55, float(weight))))
                if conf < 0.70:
                    continue
                x1, y1, x2, y2 = int(x * sx), int(y * sy), int((x + bw) * sx), int((y + bh) * sy)
                person_boxes.append((x1, y1, x2, y2, conf))
                cv2.rectangle(annotated, (x1, y1), (x2, y2), (0, 165, 255), 2)
                cv2.putText(annotated, f"Person {conf:.2f}", (x1, max(18, y1 - 8)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 165, 255), 2)
                findings.append(("Person", "person", conf))
        elif not self.person_only_mode:
            gray = cv2.cvtColor(annotated, cv2.COLOR_BGR2GRAY)
            edges = cv2.Canny(cv2.GaussianBlur(gray, (5, 5), 0), 60, 150)
            contours, _ = cv2.findContours(edges, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for cnt in sorted(contours, key=cv2.contourArea, reverse=True)[:3]:
                if cv2.contourArea(cnt) > 4500:
                    x, y, bw, bh = cv2.boundingRect(cnt)
                    cv2.rectangle(annotated, (x, y), (x + bw, y + bh), (60, 220, 100), 2)
                    cv2.putText(annotated, "Object/Equipment", (x, max(18, y - 8)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (60, 220, 100), 1)
                    findings.append(("Machine", "equipment_region", 0.70))

        if self.simulate and not self.person_only_mode and (self._sim_tick % 10 == 0):
            findings.append(("Machine", "simulated_machine_unit", 0.91))

        self._update_person_target(person_boxes, w, h)
        return annotated, findings

    def _maybe_log_event(
        self,
        category: str,
        label: str,
        confidence: float,
        annotated: np.ndarray,
    ) -> None:
        now = time.time()
        key = f"{category}:{label}"
        if now - self._last_logged_by_label.get(key, 0.0) < 6.0:
            return
        self._last_logged_by_label[key] = now

        px, py, front_dist = self.pose_provider()
        ts_str = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
        fname = f"snap_{int(now)}_{category.lower().replace(' ', '_')}.jpg"
        fpath = os.path.join(self.snapshot_dir, fname)
        cv2.imwrite(fpath, annotated)

        ev = DetectionEvent(
            timestamp=ts_str,
            category=category,
            label=label,
            confidence=round(confidence, 2),
            pose_x=round(px, 2),
            pose_y=round(py, 2),
            front_dist_m=round(front_dist, 2) if front_dist is not None else None,
            snapshot_path=fpath,
        )
        with self._lock:
            self.events.append(ev)
        self.marker_callback(category, label)

    def _get_alert_canvas(self) -> np.ndarray:
        frame = None
        with self._lock:
            if self._latest_jpeg:
                arr = np.frombuffer(self._latest_jpeg, dtype=np.uint8)
                frame = cv2.imdecode(arr, cv2.IMREAD_COLOR)
        if frame is None:
            frame = np.zeros((240, 420, 3), dtype=np.uint8)
        return frame

    def log_clearance_alert(self, sensor_tag: str, dist_m: float, label_prefix: str) -> None:
        """Log close obstacle / blocked aisle alert from LiDAR or HC-SR04 Ultrasonic."""
        frame = self._get_alert_canvas()
        cv2.putText(frame, f"{sensor_tag} OBSTACLE: {dist_m:.2f}m", (15, 40),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.72, (40, 40, 255), 2)
        self._maybe_log_event("Safety Alert", f"{label_prefix} ({dist_m:.2f}m)", 1.0, frame)

    def log_lidar_alert(self, front_dist_m: float) -> None:
        """Log close obstacle / blocked aisle detected by YDLIDAR G2."""
        self.log_clearance_alert("LIDAR", front_dist_m, "Blocked path")

    def log_ultrasonic_alert(self, ultra_dist_m: float) -> None:
        """Log close glass/low obstacle detected by HC-SR04 ultrasonic sensor."""
        self.log_clearance_alert("ULTRASONIC", ultra_dist_m, "Ultrasonic obstacle/glass")

    def log_gas_alert(self, gas_pct: float, gas_raw: int) -> None:
        """Log combustible gas / smoke hazard detected by MQ-2 sensor."""
        frame = self._get_alert_canvas()
        cv2.putText(frame, f"MQ-2 GAS ALERT: {gas_pct:.1f}% ({gas_raw}/1023)", (15, 40),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.68, (0, 140, 255), 2)
        conf = min(1.0, max(0.55, float(gas_pct) / 100.0))
        self._maybe_log_event("Hazard", "MQ-2 Gas / Smoke Leak", conf, frame)

    def _loop(self) -> None:
        while self._running:
            frame = None
            src = self.camera_source

            if src:
                if self._cap is None:
                    open_arg = int(src) if src.isdigit() else src
                    self._cap = cv2.VideoCapture(open_arg)
                if self._cap is not None and self._cap.isOpened():
                    ok, grabbed = self._cap.read()
                    if ok:
                        frame = grabbed
                    else:
                        self._cap.release()
                        self._cap = None
                        time.sleep(0.5)
            elif self.simulate:
                frame = self._generate_sim_frame()

            if frame is None:
                placeholder = np.full((360, 640, 3), (24, 28, 36), dtype=np.uint8)
                cv2.putText(placeholder, "No Phone Camera Connected", (145, 165),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.85, (180, 190, 210), 2)
                cv2.putText(placeholder, "Enter IP Webcam URL above (e.g. http://192.168.43.5:8080/video)",
                            (45, 205), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (120, 160, 220), 1)
                ok, buf = cv2.imencode(".jpg", placeholder)
                if ok:
                    with self._lock:
                        self._latest_jpeg = buf.tobytes()
                time.sleep(0.25)
                continue

            frame = cv2.resize(frame, (640, 360))
            if self.capture_dataset and time.time() - self._last_dataset_ts >= 2.0:
                os.makedirs(self.dataset_dir, exist_ok=True)
                self._last_dataset_ts = time.time()
                ds_path = os.path.join(self.dataset_dir, f"frame_{int(self._last_dataset_ts * 1000)}.jpg")
                cv2.imwrite(ds_path, frame)
                self.dataset_count += 1

            annotated, findings = self._detect_frame(frame)
            for cat, label, conf in findings:
                self._maybe_log_event(cat, label, conf, annotated)

            ok, buf = cv2.imencode(".jpg", annotated, [cv2.IMWRITE_JPEG_QUALITY, 80])
            if ok:
                with self._lock:
                    self._latest_jpeg = buf.tobytes()

            with self._lock:
                if self._rec_writer is not None:
                    now_r = time.time()
                    if now_r - self._rec_last_frame_ts >= 0.095:
                        self._rec_writer.write(annotated)
                        self._rec_last_frame_ts = now_r

            time.sleep(0.08)

    def start_recording(self, output_dir: str) -> str:
        with self._lock:
            if self._rec_writer is not None and self._rec_filename:
                return self._rec_filename
            os.makedirs(output_dir, exist_ok=True)
            ts = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
            fname = f"rover_rec_{ts}.mp4"
            fpath = os.path.join(output_dir, fname)
            writer = cv2.VideoWriter(fpath, cv2.VideoWriter_fourcc(*"mp4v"), 10.0, (640, 360))
            if not writer.isOpened():
                writer.release()
                fname = f"rover_rec_{ts}.avi"
                fpath = os.path.join(output_dir, fname)
                writer = cv2.VideoWriter(fpath, cv2.VideoWriter_fourcc(*"MJPG"), 10.0, (640, 360))
            self._rec_writer = writer
            self._rec_filename = fname
            self._rec_start_ts = time.time()
            self._rec_last_frame_ts = 0.0
            return fname

    def stop_recording(self) -> Optional[str]:
        with self._lock:
            if self._rec_writer is None:
                return self.last_recording_filename
            try:
                self._rec_writer.release()
            except Exception:
                pass
            finished = self._rec_filename
            self._rec_writer = None
            self._rec_filename = None
            self._rec_start_ts = 0.0
            if finished:
                self.last_recording_filename = finished
            return finished

    def get_recording_status(self) -> Tuple[bool, Optional[str], int, Optional[str]]:
        with self._lock:
            active = self._rec_writer is not None
            dur = int(time.time() - self._rec_start_ts) if active and self._rec_start_ts > 0 else 0
            return active, self._rec_filename, dur, self.last_recording_filename

    def get_latest_jpeg(self) -> bytes:
        with self._lock:
            return self._latest_jpeg

    def get_events(self) -> List[DetectionEvent]:
        with self._lock:
            return list(self.events)

    def get_person_target(self, max_age_s: float = 1.2) -> Optional[Dict[str, float]]:
        with self._lock:
            if not self._person_target:
                return None
            if time.time() - self._person_target["ts"] > max_age_s:
                return None
            return dict(self._person_target)

    def clear_events(self) -> None:
        with self._lock:
            self.events.clear()
            self._last_logged_by_label.clear()
            self._person_target = None
