#!/usr/bin/env python3
"""Low-latency ROS 2 -> NIDAR-GCS HTTP/MJPEG bridge + live Mac perception dashboard.

Key latency optimizations:
- ROS 2 QoS KEEP_LAST(depth=1) + BEST_EFFORT + VOLATILE (no DDS queue buildup).
- Non-blocking ROS 2 callback (< 0.1 ms): stores latest frame only & wakes condition var.
- Raw /camera/video & /camera/frame completely decoupled from perception thread.
- Latest-frame-only MJPEG push with TCP_NODELAY (no time.sleep lag, drops stale frames).
- Configurable stream resolution, JPEG quality, max FPS, and perception toggle.
"""

import argparse
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import socket
import sys
import threading
import time
from urllib.parse import parse_qs, urlparse

import cv2
import numpy as np

# Prevent OpenCV multi-thread oversubscription alongside usb_cam & ROS 2 DDS threads on 4-core Pi 5
cv2.setNumThreads(1)
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String

SCRIPTS_DIR = Path(__file__).resolve().parent
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

from obsbot_perception import (  # noqa: E402
    AdaptiveFloorWallSegmenter,
    CalibratedGroundProjector,
    SparseOpticalFlowTracker,
    analyze_geometry_and_structures,
    detect_survivor_candidates,
    load_camera_calibration,
    render_birdseye_view,
    undistort_image,
)

LATEST_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)

DASHBOARD_HTML = """<!doctype html>
<html><head><meta charset="utf-8"><title>NIDAR AirMouse — OBSBOT Live</title>
<style>
body{background:#0f1419;color:#e6edf3;font-family:system-ui,sans-serif;margin:16px}
.row{display:flex;gap:10px;flex-wrap:wrap;align-items:center;margin-bottom:12px}
button{background:#1f2937;color:#e6edf3;border:1px solid #374151;padding:7px 12px;border-radius:6px;cursor:pointer}
button.active{background:#2563eb;border-color:#3b82f6}
.card{background:#161b22;border:1px solid #30363d;border-radius:8px;padding:12px}
img{max-width:100%;border-radius:6px;border:1px solid #30363d}
pre{margin:0;font-size:13px;line-height:1.4}
</style></head><body>
<h2>NIDAR AirMouse — OBSBOT Meet SE (Low-Latency Live Feed)</h2>
<div class="row">
  <button onclick="setRaw()" class="active" id="btn-raw">Raw Low-Latency (/camera/video)</button>
  <button onclick="setMode('crosshair')" id="btn-crosshair">Optical Center Crosshair</button>
  <button onclick="setMode('combined')" id="btn-combined">Combined Perception</button>
  <button onclick="setMode('undistorted')" id="btn-undistorted">Undistorted</button>
  <button onclick="setMode('segmentation')" id="btn-segmentation">Floor/Wall Mask</button>
  <button onclick="setMode('boundaries')" id="btn-boundaries">Boundaries & Distances</button>
  <button onclick="setMode('birdseye')" id="btn-birdseye">Bird's-Eye Virtual Scan</button>
  <button onclick="setMode('flow')" id="btn-flow">Optical Flow</button>
  <button onclick="togglePerc()" id="btn-perc">Toggle Perception</button>
</div>
<div class="row" style="align-items:flex-start">
  <div class="card" style="flex:2;min-width:480px"><img id="stream" src="/camera/video"></div>
  <div class="card" style="flex:1;min-width:280px"><h3>Live Telemetry</h3><pre id="stats">Loading...</pre></div>
</div>
<script>
function clearActive(){document.querySelectorAll('button').forEach(b=>b.classList.remove('active'));}
function setRaw(){clearActive();document.getElementById('btn-raw').classList.add('active');document.getElementById('stream').src='/camera/video?t='+Date.now();}
function setMode(m){clearActive();document.getElementById('btn-'+m).classList.add('active');document.getElementById('stream').src='/camera/perception/video?mode='+m+'&t='+Date.now();}
async function togglePerc(){await fetch('/camera/perception/toggle');}
setInterval(async()=>{
  try{
    const r=await fetch('/camera/perception/status');
    const j=await r.json();
    document.getElementById('stats').textContent=JSON.stringify(j,null,2);
  }catch(e){document.getElementById('stats').textContent='Disconnected: '+e;}
}, 750);
</script></body></html>"""

CALIB_PATTERN_HTML = """<!doctype html>
<html><head><meta charset="utf-8"><title>OBSBOT Calibration Target</title>
<style>
body{margin:0;background:#fff;color:#111;font-family:system-ui,sans-serif;display:flex;flex-direction:column;align-items:center;justify-content:center;min-height:100vh}
.bar{position:fixed;top:8px;left:8px;background:rgba(255,255,255,0.92);padding:6px 10px;border:1px solid #ccc;border-radius:6px;font-size:13px}
</style></head><body>
<div class="bar">
  <b>9x7 Squares (8x6 internal corners)</b> | Measure 1 square width in <b>mm</b> with a ruler on screen, then hold screen flat at varied angles/corners.
</div>
<svg id="cb" width="720" height="560" viewBox="0 0 9 7" style="border:24px solid #fff;box-shadow:0 0 0 1px #ddd">
  <rect width="9" height="7" fill="#fff"/>
  <script>
    const svg=document.getElementById('cb');
    for(let r=0;r<7;r++)for(let c=0;c<9;c++){
      if((r+c)%2===0){
        const el=document.createElementNS('http://www.w3.org/2000/svg','rect');
        el.setAttribute('x',c);el.setAttribute('y',r);el.setAttribute('width',1);el.setAttribute('height',1);el.setAttribute('fill','#000');
        svg.appendChild(el);
      }
    }
  </script>
</svg></body></html>"""


class SharedCameraState:
    def __init__(
        self,
        stale_timeout_s: float = 2.0,
        calib_path: str | None = None,
        height_m: float = 0.5,
        pitch_deg: float = -35.0,
        stream_width: int = 640,
        stream_height: int = 360,
        jpeg_quality: int = 65,
        perception_enabled: bool = True,
        perception_hz: float = 5.0,
    ):
        self.lock = threading.Lock()
        self.frame_cond = threading.Condition(self.lock)
        self.perc_cond = threading.Condition(self.lock)
        self.stale_timeout_s = stale_timeout_s
        self.stream_width = stream_width
        self.stream_height = stream_height
        self.jpeg_quality = jpeg_quality
        self.perception_enabled = perception_enabled
        self.perception_hz = perception_hz

        self.last_jpeg: bytes | None = None
        self.bgr_seq: int = -1
        self.bgr_cached: np.ndarray | None = None
        self.stream_jpeg_seq: int = -1
        self.stream_jpeg_cached: bytes | None = None
        self.frame_seq: int = 0
        self.last_rx_mono: float | None = None
        self.last_frame_iso: str | None = None
        self.health: dict = {"status": "CONNECTING", "fps": 0.0, "width": None, "height": None}
        self.height_m = height_m
        self.pitch_deg = pitch_deg

        self.calib = None
        self.calib_error = None
        if calib_path:
            try:
                self.calib = load_camera_calibration(calib_path)
            except Exception as exc:
                self.calib_error = str(exc)

        self.segmenter = AdaptiveFloorWallSegmenter()
        self.flow = SparseOpticalFlowTracker()
        self.projector = (
            CalibratedGroundProjector(self.calib, mount_pitch_deg=self.pitch_deg)
            if self.calib is not None else None
        )
        self.last_perc_mono = 0.0
        self.last_perc_view_mono = 0.0
        self.active_perc_mode = "combined"
        self.last_perc_summary: dict = {
            "calibrated": self.calib is not None,
            "calibration_error": self.calib_error,
            "perception_enabled": self.perception_enabled,
        }
        self.rendered_modes: dict[str, bytes] = {}
        self.perc_seq: int = 0
        self.external_detections: list[dict] = []
        self.external_det_mono: float = 0.0
        self._stop = False

    def update_external_detections(self, dets: list[dict]) -> None:
        with self.lock:
            self.external_detections = list(dets)
            self.external_det_mono = time.monotonic()

    def update_frame(self, data: bytes) -> None:
        """Non-blocking (< 0.1 ms) latest-frame-only update called by ROS 2 subscriber."""
        now = time.monotonic()
        iso = datetime.now(timezone.utc).isoformat()
        with self.lock:
            self.last_jpeg = bytes(data)
            self.frame_seq += 1
            self.last_rx_mono = now
            self.last_frame_iso = iso
            self.frame_cond.notify_all()
            if self.perception_enabled:
                self.perc_cond.notify_all()

    def _decode_once(self, raw_jpeg: bytes, seq: int) -> np.ndarray | None:
        """Decode JPEG at most once per frame_seq across streaming & perception consumers."""
        with self.lock:
            if self.bgr_seq == seq and self.bgr_cached is not None:
                return self.bgr_cached
        bgr = cv2.imdecode(np.frombuffer(raw_jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)
        if bgr is not None:
            with self.lock:
                self.bgr_seq = seq
                self.bgr_cached = bgr
        return bgr

    def _encode_stream_jpeg(self, raw_jpeg: bytes, seq: int) -> bytes:
        """Return pass-through JPEG if stream_width<=0, else libjpeg-turbo SIMD reduced decode + encode."""
        if self.stream_width <= 0 or self.stream_height <= 0:
            return raw_jpeg
        with self.lock:
            if self.stream_jpeg_seq == seq and self.stream_jpeg_cached is not None:
                return self.stream_jpeg_cached
        # Use IMREAD_REDUCED_COLOR_2 (640x360 directly in libjpeg-turbo SIMD IDCT, ~2.7 ms vs ~6.6 ms)
        flag = cv2.IMREAD_REDUCED_COLOR_2 if self.stream_width <= 640 else cv2.IMREAD_COLOR
        bgr = cv2.imdecode(np.frombuffer(raw_jpeg, dtype=np.uint8), flag)
        if bgr is None:
            return raw_jpeg
        if bgr.shape[1] != self.stream_width or bgr.shape[0] != self.stream_height:
            bgr = cv2.resize(bgr, (self.stream_width, self.stream_height), interpolation=cv2.INTER_NEAREST)
        q = self.jpeg_quality if self.jpeg_quality > 0 else 70
        ok, enc = cv2.imencode(".jpg", bgr, [int(cv2.IMWRITE_JPEG_QUALITY), q])
        out = bytes(enc) if ok else raw_jpeg
        with self.lock:
            self.stream_jpeg_seq = seq
            self.stream_jpeg_cached = out
        return out

    def wait_next_frame(self, last_seq: int, timeout_s: float = 2.0) -> tuple[int, bytes | None, float | None]:
        """Block until a newer frame_seq arrives (zero-polling wakeup); drops intermediate stale frames."""
        deadline = time.monotonic() + timeout_s
        with self.lock:
            while not self._stop and self.frame_seq == last_seq:
                rem = deadline - time.monotonic()
                if rem <= 0:
                    return last_seq, None, None
                self.frame_cond.wait(timeout=rem)
            if self._stop or self.last_jpeg is None or self.last_rx_mono is None:
                return last_seq, None, None
            if time.monotonic() - self.last_rx_mono > self.stale_timeout_s:
                return self.frame_seq, None, None
            seq = self.frame_seq
            raw = self.last_jpeg
            rx_t = self.last_rx_mono
        return seq, self._encode_stream_jpeg(raw, seq), rx_t

    def start_perception_worker(self) -> threading.Thread:
        t = threading.Thread(target=self._perception_loop, daemon=True)
        t.start()
        return t

    def stop(self) -> None:
        with self.lock:
            self._stop = True
            self.frame_cond.notify_all()
            self.perc_cond.notify_all()

    def _perception_loop(self) -> None:
        last_seq = -1
        min_period = 1.0 / max(0.2, self.perception_hz)
        while True:
            with self.lock:
                while not self._stop and (not self.perception_enabled or self.frame_seq == last_seq):
                    self.perc_cond.wait(timeout=0.5)
                if self._stop:
                    return
                now = time.monotonic()
                rem = min_period - (now - self.last_perc_mono)
                if rem > 0.002:
                    self.perc_cond.wait(timeout=rem)
                    continue
                seq = self.frame_seq
                raw = self.last_jpeg
            if raw is None:
                continue
            last_seq = seq
            self._process_perception(raw, seq, time.monotonic())

    def _process_perception(self, jpeg_bytes: bytes, seq: int, now: float) -> None:
        t0 = time.perf_counter()
        render_views = (not self.rendered_modes) or ((now - self.last_perc_view_mono) < 5.0)
        mode = self.active_perc_mode if render_views else None
        need_full = mode in ("undistorted", "crosshair", "segmentation", "boundaries", "combined")

        # Use 320x180 SIMD reduced decode (~1.7 ms) when full-res visualization is not needed
        if need_full:
            bgr_full = self._decode_once(jpeg_bytes, seq)
            if bgr_full is None:
                return
            h, w = bgr_full.shape[:2]
            bgr_work = bgr_full
            out_size = None
        else:
            bgr_work = cv2.imdecode(np.frombuffer(jpeg_bytes, dtype=np.uint8), cv2.IMREAD_REDUCED_COLOR_4)
            if bgr_work is None:
                return
            w = self.calib.width if self.calib else 1280
            h = self.calib.height if self.calib else 720
            bgr_full = bgr_work
            out_size = (w, h)

        need_und = mode in ("undistorted", "crosshair")
        und = undistort_image(bgr_full, self.calib) if (need_und and self.calib is not None) else bgr_full

        seg = self.segmenter.segment(
            bgr_work, proc_width=320, return_full_masks=(mode == "segmentation"), output_size=out_size
        )
        cols, wrows = seg["cols"], seg["wall_rows"]
        valid_rows = wrows >= 0

        if self.projector is not None:
            xf, yl, vmask = self.projector.ground_points(cols[valid_rows], wrows[valid_rows], height_m=self.height_m, already_undistorted=False)
            geom = analyze_geometry_and_structures(xf, yl, vmask, seg["col_conf"][valid_rows])
        else:
            xf = yl = vmask = np.array([])
            geom = {"classification": "UNCALIBRATED", "frontal_m": None, "left_m": None, "right_m": None, "confidence": seg["confidence"]}

        # On-demand diagnostics: run survivor candidate / optical flow only when needed
        surv = detect_survivor_candidates(bgr_work, proc_width=320) if render_views else []
        if mode == "flow":
            fy_px = self.calib.fy if self.calib is not None else 600.0
            fl = self.flow.update(bgr_work, height_m=self.height_m, fy_px=fy_px)
        else:
            fl = {"status": "ON_DEMAND_IDLE", "inliers": 0}
        proc_ms = round((time.perf_counter() - t0) * 1000.0, 2)

        modes = {}
        if render_views and mode is not None:
            disp_w = self.stream_width if self.stream_width > 0 else 640
            disp_h = self.stream_height if self.stream_height > 0 else 360
            q = self.jpeg_quality if self.jpeg_quality > 0 else 65
            img_out = None
            if mode == "crosshair":
                img_out = und.copy()
                if self.calib is not None:
                    ocx = int(round(self.calib.cx * (w / float(self.calib.width))))
                    ocy = int(round(self.calib.cy * (h / float(self.calib.height))))
                    cv2.line(img_out, (ocx - 36, ocy), (ocx + 36, ocy), (0, 255, 0), 2)
                    cv2.line(img_out, (ocx, ocy - 36), (ocx, ocy + 36), (0, 255, 0), 2)
                    cv2.circle(img_out, (ocx, ocy), 6, (0, 255, 255), 2)
                    cv2.putText(img_out, f"Optical Center ({self.calib.cx:.1f}, {self.calib.cy:.1f})", (12, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 0), 2)
            elif mode == "undistorted":
                img_out = und
            elif mode == "segmentation":
                img_out = bgr_full.copy()
                img_out[seg["floor_mask"]] = (img_out[seg["floor_mask"]] * 0.6 + np.array([0, 140, 0]) * 0.4).astype(np.uint8)
                img_out[seg["wall_mask"]] = (img_out[seg["wall_mask"]] * 0.65 + np.array([0, 0, 160]) * 0.35).astype(np.uint8)
            elif mode == "flow":
                img_out = bgr_full.copy()
                cv2.putText(img_out, f"Flow: {fl['status']} inliers={fl['inliers']} dx={fl.get('dx_m',0)}m", (12, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
            elif mode in ("boundaries", "birdseye", "combined"):
                if self.calib is not None:
                    bird = render_birdseye_view(xf, yl, vmask, geom)
                else:
                    bird = np.full((420, 420, 3), 24, dtype=np.uint8)
                    cv2.putText(bird, "PENDING INTRINSIC CALIBRATION", (35, 210), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 180, 255), 2)
                if mode == "birdseye":
                    img_out = bird
                else:
                    bnd_vis = bgr_full.copy()
                    for c, r in zip(cols[valid_rows], wrows[valid_rows]):
                        cv2.circle(bnd_vis, (int(c), int(r)), 3, (0, 255, 255), -1)
                    for s in surv:
                        x, y, bw, bh = s["bbox_xywh"]
                        cv2.rectangle(bnd_vis, (x, y), (x + bw, y + bh), (255, 0, 255), 2)
                    with self.lock:
                        ext_dets = list(self.external_detections) if (time.monotonic() - self.external_det_mono) <= 2.0 else []
                    for d in ext_dets:
                        bbox = d.get("bbox_xywh")
                        if not bbox or len(bbox) != 4:
                            continue
                        x, y, bw, bh = [int(v) for v in bbox]
                        conf = float(d.get("confidence", 0.0))
                        label = f"{d.get('class', 'person')} {conf:.2f}"
                        cv2.rectangle(bnd_vis, (x, y), (x + bw, y + bh), (0, 255, 0), 2)
                        cv2.putText(bnd_vis, label, (x, max(18, y - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)
                    cv2.putText(bnd_vis, f"{geom.get('classification')} | F:{geom.get('frontal_m')}m L:{geom.get('left_m')}m R:{geom.get('right_m')}m | {proc_ms}ms", (12, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (0, 255, 255), 2)
                    if mode == "boundaries":
                        img_out = bnd_vis
                    else:
                        img_out = np.hstack([cv2.resize(bnd_vis, (int(disp_w * 0.65), disp_h)), cv2.resize(bird, (int(disp_w * 0.35), disp_h))])
            if img_out is not None:
                if img_out.shape[1] > disp_w and mode not in ("birdseye", "combined"):
                    img_out = cv2.resize(img_out, (disp_w, disp_h), interpolation=cv2.INTER_LINEAR)
                ok, enc = cv2.imencode(".jpg", img_out, [int(cv2.IMWRITE_JPEG_QUALITY), q])
                if ok:
                    modes[mode] = bytes(enc)

        with self.lock:
            self.last_perc_mono = now
            if modes:
                self.rendered_modes.update(modes)
            self.perc_seq += 1
            self.last_perc_summary = {
                "perception_enabled": self.perception_enabled,
                "calibrated": self.calib is not None,
                "calibration_error": self.calib_error,
                "bench_height_m": self.height_m,
                "bench_pitch_deg": self.pitch_deg,
                "segmentation_confidence": seg["confidence"],
                "unknown_fraction": seg["unknown_fraction"],
                "geometry": geom,
                "optical_flow": fl,
                "survivor_candidates": len(surv),
                "processing_latency_ms": proc_ms,
                "observation_only": True,
            }

    def update_health(self, payload: dict) -> None:
        with self.lock:
            self.health = payload

    def snapshot_status(self) -> dict:
        now = time.monotonic()
        with self.lock:
            age = round(now - self.last_rx_mono, 3) if self.last_rx_mono is not None else None
            h = dict(self.health)
            if self.last_rx_mono is None:
                state, err = "OFFLINE", "No OBSBOT frames received yet on /obsbot/image_raw/compressed"
            elif age is not None and age > self.stale_timeout_s:
                state, err = "OFFLINE", f"OBSBOT frame stale ({age:.2f}s > {self.stale_timeout_s:.1f}s)"
            elif h.get("status") == "STALE":
                state, err = "ERROR", f"Low FPS or delayed frames (fps={h.get('fps')}, age={age}s)"
            else:
                state, err = "ONLINE", None
            w, ht = h.get("width"), h.get("height")
            return {
                "status": state,
                "device": "/dev/v4l/by-id/usb-Remo_Tech_Co.__Ltd._OBSBOT_Meet_SE-video-index0",
                "backend": "ros2_usb_cam",
                "resolution": f"{w}x{ht}" if (w and ht) else None,
                "stream_resolution": f"{self.stream_width}x{self.stream_height}" if self.stream_width > 0 else "native",
                "jpeg_quality": self.jpeg_quality,
                "perception_enabled": self.perception_enabled,
                "fps": h.get("fps", 0.0),
                "frame_age_s": age,
                "last_frame_at": self.last_frame_iso,
                "calibrated": self.calib is not None,
                "error": err,
            }

    def get_fresh_jpeg(self, mode: str | None = None) -> bytes | None:
        now = time.monotonic()
        with self.lock:
            if mode:
                self.active_perc_mode = mode
                self.last_perc_view_mono = now
            if self.last_jpeg is None or self.last_rx_mono is None or (now - self.last_rx_mono > self.stale_timeout_s):
                return None
            if mode and mode in self.rendered_modes:
                return self.rendered_modes[mode]
            raw = self.last_jpeg
            seq = self.frame_seq
        return self._encode_stream_jpeg(raw, seq)


def make_handler(shared: SharedCameraState, max_stream_fps: float):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            return

        def setup(self):
            super().setup()
            try:
                self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                self.connection.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 65536)
            except Exception:
                pass

        def _send_json(self, code: int, obj: dict) -> None:
            body = json.dumps(obj).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            parsed = urlparse(self.path)
            path = parsed.path
            qs = parse_qs(parsed.query)
            mode = qs.get("mode", ["combined"])[0]

            if path == "/":
                body = DASHBOARD_HTML.encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return
            if path == "/calibration-pattern":
                body = CALIB_PATTERN_HTML.encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return
            if path == "/health":
                st = shared.snapshot_status()
                self._send_json(200, {"ok": True, "camera_status": st["status"]})
                return
            if path == "/camera/status":
                self._send_json(200, shared.snapshot_status())
                return
            if path == "/camera/info":
                st = shared.snapshot_status()
                st["max_stream_fps"] = max_stream_fps
                st["topic"] = "/obsbot/image_raw/compressed"
                self._send_json(200, st)
                return
            if path == "/camera/perception/toggle":
                with shared.lock:
                    if "enabled" in qs:
                        shared.perception_enabled = qs["enabled"][0] in ("1", "true", "True")
                    else:
                        shared.perception_enabled = not shared.perception_enabled
                    enabled = shared.perception_enabled
                    shared.perc_cond.notify_all()
                self._send_json(200, {"perception_enabled": enabled})
                return
            if path == "/camera/perception/status":
                with shared.lock:
                    perc = dict(shared.last_perc_summary)
                    perc["perception_enabled"] = shared.perception_enabled
                    ext_fresh = (time.monotonic() - shared.external_det_mono) <= 2.0
                    perc["survivor_detector_active"] = ext_fresh
                    perc["survivor_detections"] = list(shared.external_detections) if ext_fresh else []
                perc["camera"] = shared.snapshot_status()
                self._send_json(200, perc)
                return
            if path in ("/camera/frame", "/camera/perception/frame"):
                jpg = shared.get_fresh_jpeg(mode if path.endswith("perception/frame") else None)
                if jpg is None:
                    self._send_json(503, {"detail": shared.snapshot_status()["error"] or "Camera offline"})
                    return
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(jpg)))
                self.end_headers()
                self.wfile.write(jpg)
                return
            if path == "/camera/video":
                if shared.get_fresh_jpeg() is None:
                    self._send_json(503, {"detail": shared.snapshot_status()["error"] or "Camera offline"})
                    return
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                min_dt = 1.0 / max(1.0, max_stream_fps)
                last_seq = -1
                last_sent_t = 0.0
                try:
                    while True:
                        seq, jpg, _ = shared.wait_next_frame(last_seq, timeout_s=2.0)
                        if jpg is None:
                            break
                        last_seq = seq
                        now = time.monotonic()
                        if now - last_sent_t < min_dt:
                            continue  # drop intermediate frame to cap FPS without sleeping!
                        last_sent_t = now
                        header = (
                            b"--frame\r\nContent-Type: image/jpeg\r\n"
                            + f"Content-Length: {len(jpg)}\r\n\r\n".encode("ascii")
                        )
                        self.wfile.write(header + jpg + b"\r\n")
                        self.wfile.flush()
                except (BrokenPipeError, ConnectionResetError):
                    pass
                return
            if path == "/camera/perception/video":
                if shared.get_fresh_jpeg(mode) is None:
                    self._send_json(503, {"detail": shared.snapshot_status()["error"] or "Camera offline"})
                    return
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                interval = 1.0 / max(1.0, min(max_stream_fps, shared.perception_hz))
                try:
                    while True:
                        jpg = shared.get_fresh_jpeg(mode)
                        if jpg is None:
                            break
                        header = (
                            b"--frame\r\nContent-Type: image/jpeg\r\n"
                            + f"Content-Length: {len(jpg)}\r\n\r\n".encode("ascii")
                        )
                        self.wfile.write(header + jpg + b"\r\n")
                        self.wfile.flush()
                        time.sleep(interval)
                except (BrokenPipeError, ConnectionResetError):
                    pass
                return
            self._send_json(404, {"detail": "Not found"})

    return Handler


class ObsbotGcsBridgeNode(Node):
    def __init__(self, shared: SharedCameraState):
        super().__init__("obsbot_gcs_bridge")
        self.shared = shared
        self.create_subscription(
            CompressedImage, "/obsbot/image_raw/compressed",
            lambda m: self.shared.update_frame(m.data), LATEST_QOS,
        )
        self.create_subscription(
            String, "/obsbot/health",
            lambda m: self.shared.update_health(json.loads(m.data)), 10,
        )
        self.create_subscription(
            String, "/obsbot/survivor_detections",
            lambda m: self.shared.update_external_detections(json.loads(m.data).get("detections", [])), 10,
        )


def main() -> int:
    parser = argparse.ArgumentParser(allow_abbrev=False)
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8081)
    parser.add_argument("--max-stream-fps", type=float, default=20.0)
    parser.add_argument("--stream-width", type=int, default=640, help="0 = native 720p pass-through")
    parser.add_argument("--stream-height", type=int, default=360, help="0 = native 720p pass-through")
    parser.add_argument("--jpeg-quality", type=int, default=65)
    parser.add_argument("--disable-perception", action="store_true")
    parser.add_argument("--perception-hz", type=float, default=10.0)
    parser.add_argument("--calib", default=str(SCRIPTS_DIR.parent / "calibration" / "obsbot_meet_se_720p.yaml"))
    parser.add_argument("--height-m", type=float, default=0.50)
    parser.add_argument("--pitch-deg", type=float, default=-35.0)
    args = parser.parse_args()

    shared = SharedCameraState(
        calib_path=args.calib,
        height_m=args.height_m,
        pitch_deg=args.pitch_deg,
        stream_width=args.stream_width,
        stream_height=args.stream_height,
        jpeg_quality=args.jpeg_quality,
        perception_enabled=not args.disable_perception,
        perception_hz=args.perception_hz,
    )
    shared.start_perception_worker()
    server = ThreadingHTTPServer((args.host, args.port), make_handler(shared, args.max_stream_fps))
    http_thread = threading.Thread(target=server.serve_forever, daemon=True)
    http_thread.start()

    rclpy.init()
    node = ObsbotGcsBridgeNode(shared)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        shared.stop()
        server.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
