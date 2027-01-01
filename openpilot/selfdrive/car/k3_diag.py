import datetime
import json
import math
import os
import queue
import threading
import time
from pathlib import Path
from urllib.parse import urlparse

import requests

from opendbc.car.hyundai.k3 import CurveMarginMode, k3_mads_brake_mode
from openpilot.cereal import log
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.car.k3_lfa import LfaAction

EVENT_NAMES = {v: k for k, v in log.OnroadEvent.EventName.schema.enumerants.items()}
STATE_NAMES = {v: k for k, v in log.SelfdriveState.OpenpilotState.schema.enumerants.items()}

DEFAULT_DIAG_PATH = Path(os.environ.get("K3_DIAG_PATH", "/data/k3_diag.jsonl"))
MAX_DIAG_BYTES = 256 * 1024
MAX_BUNDLE_EVENTS = 400
UPLOAD_TIMEOUT_S = 10.0


class K3DiagWriter:
  """Non-blocking JSONL + cloudlog writer so 100 Hz control loops never touch disk I/O."""
  def __init__(self, path: Path = DEFAULT_DIAG_PATH):
    self.path = Path(path)
    self._queue: queue.Queue[dict] = queue.Queue(maxsize=256)
    self._thread: threading.Thread | None = None
    self._lock = threading.Lock()

  def _ensure_thread(self) -> None:
    if self._thread is not None and self._thread.is_alive():
      return
    with self._lock:
      if self._thread is None or not self._thread.is_alive():
        self._thread = threading.Thread(target=self._worker, name="k3_diag_writer", daemon=True)
        self._thread.start()

  def emit(self, kind: str, **fields) -> None:
    record = {"mono_s": round(time.monotonic(), 3), "kind": kind, **fields}
    try:
      cloudlog.event(kind, **fields)
    except Exception:
      pass
    self._ensure_thread()
    try:
      self._queue.put_nowait(record)
    except queue.Full:
      pass

  def flush(self, timeout: float = 1.0) -> None:
    deadline = time.monotonic() + timeout
    while not self._queue.empty() and time.monotonic() < deadline:
      time.sleep(0.01)

  def _worker(self) -> None:
    while True:
      record = self._queue.get()
      try:
        self.path.parent.mkdir(parents=True, exist_ok=True)
        if self.path.exists() and self.path.stat().st_size >= MAX_DIAG_BYTES:
          rotated = self.path.with_suffix(self.path.suffix + ".1")
          self.path.replace(rotated)
        line = json.dumps(record, separators=(",", ":"), ensure_ascii=True) + "\n"
        with self.path.open("a", encoding="utf-8") as f:
          f.write(line)
      except Exception:
        pass
      finally:
        self._queue.task_done()


_DEFAULT_WRITER: K3DiagWriter | None = None


def get_diag_writer() -> K3DiagWriter:
  global _DEFAULT_WRITER
  if _DEFAULT_WRITER is None or _DEFAULT_WRITER.path != Path(os.environ.get("K3_DIAG_PATH", str(DEFAULT_DIAG_PATH))):
    _DEFAULT_WRITER = K3DiagWriter(Path(os.environ.get("K3_DIAG_PATH", str(DEFAULT_DIAG_PATH))))
  return _DEFAULT_WRITER


class K3MadsDiagTracker:
  """Track MADS button edges, state transitions, Panda health, and refusal reasons in selfdrived."""
  HEARTBEAT_FRAMES = 500  # 5.0s at 100 Hz

  def __init__(self, CP, writer: K3DiagWriter | None = None):
    self.writer = writer or get_diag_writer()
    self.brake_mode = k3_mads_brake_mode(CP).name
    self.configured_safety_param = int(CP.safetyConfigs[0].safetyParam) if len(CP.safetyConfigs) else -1
    self._last_sig: tuple | None = None
    self._last_emit_frame = -self.HEARTBEAT_FRAMES

  def record(self, frame: int, CS, lfa: LfaAction, enabled: bool, active: bool, state_val,
             pandas, event_names: list, alert_text_1: str = "", alert_text_2: str = "",
             not_running: set[str] | None = None) -> None:
    state_raw = getattr(state_val, "raw", state_val)
    state_name = STATE_NAMES.get(state_raw, str(state_val))
    buttons = [f"{b.type}:{int(bool(b.pressed))}" for b in CS.buttonEvents]
    if len(pandas) >= 1:
      ps = pandas[0]
      p_model = str(ps.safetyModel)
      p_param = int(ps.safetyParam)
      p_allowed = bool(ps.controlsAllowed)
      p_fault_status = str(ps.faultStatus)
      p_faults = [str(f) for f in ps.faults]
      p_rx_inv = bool(ps.safetyRxChecksInvalid)
      p_hb_lost = bool(ps.heartbeatLost)
    else:
      p_model, p_param, p_allowed, p_fault_status, p_faults, p_rx_inv, p_hb_lost = "none", -1, False, "none", [], False, False

    ev_names = [EVENT_NAMES.get(getattr(e, "raw", e), str(e)) for e in event_names]
    dead_procs = sorted(not_running) if not_running else []
    sig = (
      lfa.name,
      bool(enabled),
      bool(active),
      state_name,
      bool(CS.cruiseState.enabled),
      bool(CS.cruiseState.available),
      bool(CS.brakePressed),
      bool(CS.standstill),
      str(CS.gearShifter),
      p_model,
      p_param,
      p_allowed,
      p_fault_status,
      tuple(p_faults),
      p_rx_inv,
      p_hb_lost,
      tuple(ev_names),
      tuple(dead_procs),
    )

    periodic = (not CS.standstill) and (frame - self._last_emit_frame >= self.HEARTBEAT_FRAMES)
    if not buttons and sig == self._last_sig and not periodic:
      return

    self._last_sig = sig
    self._last_emit_frame = frame
    alert = " / ".join(t for t in (alert_text_1, alert_text_2) if t)
    self.writer.emit(
      "k3_mads_diag",
      frame=int(frame),
      lfa=lfa.name,
      brake_mode=self.brake_mode,
      cfg_param=self.configured_safety_param,
      enabled=bool(enabled),
      active=bool(active),
      state=state_name,
      buttons=buttons,
      v_kph=round(float(CS.vEgo) * 3.6, 1),
      v_clu_kph=round(float(CS.vEgoCluster) * 3.6, 1),
      v_cruise=round(float(CS.vCruise), 1),
      v_cruise_clu=round(float(CS.vCruiseCluster), 1),
      gear=str(CS.gearShifter),
      standstill=bool(CS.standstill),
      brake=bool(CS.brakePressed),
      gas=bool(CS.gasPressed),
      steer_pressed=bool(CS.steeringPressed),
      scc_on=bool(CS.cruiseState.enabled),
      scc_avail=bool(CS.cruiseState.available),
      block_pcm=bool(CS.blockPcmEnable),
      can_valid=bool(CS.canValid and not CS.canTimeout),
      p_model=p_model,
      p_param=p_param,
      p_allowed=p_allowed,
      p_fault_status=p_fault_status,
      p_faults=p_faults,
      p_rx_inv=p_rx_inv,
      p_hb_lost=p_hb_lost,
      events=ev_names,
      not_running=dead_procs,
      alert=alert,
    )


class K3CurveDiagTracker:
  """Sample curve tracking, inside-lane clearance, and curvature trim in controlsd."""
  SAMPLE_FRAMES = 100  # 1.0s at 100 Hz

  def __init__(self, writer: K3DiagWriter | None = None):
    self.writer = writer or get_diag_writer()
    self._frame = 0
    self._last_mode: CurveMarginMode | None = None
    self._last_emit_frame = -self.SAMPLE_FRAMES

  def record(self, mode: CurveMarginMode, lat_active: bool, CS, model_v2,
             raw_curv: float, adj_curv: float, act_curv: float, trim: float,
             torque: float, steer_limited: bool, edge_trim: float = 0.0, unwind_trim: float = 0.0,
             steer_max_can: int = 255, scc_curve_kph: float = 0.0) -> None:
    self._frame += 1
    mode_changed = mode != self._last_mode
    self._last_mode = mode

    curving = lat_active and (abs(raw_curv) >= 0.0015 or trim > 1e-4 or abs(edge_trim) > 1e-4 or abs(unwind_trim) > 1e-5
                              or bool(CS.leftBlinker or CS.rightBlinker))
    due = (self._frame - self._last_emit_frame) >= self.SAMPLE_FRAMES
    if not mode_changed and not (curving and due):
      return

    left_y = right_y = lane_w = inside_gap = inside_shift = prob = 0.0
    re_ly = re_ry = re_lconf = re_rconf = 0.0
    turn_l = turn_r = 0.0
    try:
      if hasattr(model_v2, "meta") and len(model_v2.meta.desireState) >= 3:
        turn_l = float(model_v2.meta.desireState[1])
        turn_r = float(model_v2.meta.desireState[2])
      if len(model_v2.roadEdges) >= 2 and len(model_v2.roadEdgeStds) >= 2:
        if len(model_v2.roadEdges[0].y):
          re_ly = float(model_v2.roadEdges[0].y[0])
        if len(model_v2.roadEdges[1].y):
          re_ry = float(model_v2.roadEdges[1].y[0])
        re_lconf = max(0.0, min(1.0, 1.0 - float(model_v2.roadEdgeStds[0])))
        re_rconf = max(0.0, min(1.0, 1.0 - float(model_v2.roadEdgeStds[1])))
      if len(model_v2.laneLines) >= 3 and len(model_v2.laneLineProbs) >= 3:
        ly = float(model_v2.laneLines[1].y[0]) if len(model_v2.laneLines[1].y) else 0.0
        ry = float(model_v2.laneLines[2].y[0]) if len(model_v2.laneLines[2].y) else 0.0
        p = min(float(model_v2.laneLineProbs[1]), float(model_v2.laneLineProbs[2]))
        if all(math.isfinite(v) for v in (ly, ry, p)):
          left_y, right_y, prob = ly, ry, p
          lane_w = max(0.0, right_y - left_y)
          if raw_curv > 1e-5:
            inside_gap = abs(right_y)  # +curvature = right turn -> right line (+y) is inside
            inside_shift = -(left_y + right_y) / 2.0
          elif raw_curv < -1e-5:
            inside_gap = abs(left_y)  # -curvature = left turn -> left line (-y) is inside
            inside_shift = (left_y + right_y) / 2.0
    except Exception:
      pass

    self._last_emit_frame = self._frame
    self.writer.emit(
      "k3_curve_diag",
      frame=self._frame,
      mode=mode.name,
      lat_active=bool(lat_active),
      v_kph=round(float(CS.vEgo) * 3.6, 1),
      raw_curv=round(float(raw_curv), 6),
      adj_curv=round(float(adj_curv), 6),
      act_curv=round(float(act_curv), 6),
      trim=round(float(trim), 4),
      edge_trim=round(float(edge_trim), 4),
      unwind_trim=round(float(unwind_trim), 5),
      blinker=("LR" if (CS.leftBlinker and CS.rightBlinker) else ("L" if CS.leftBlinker else ("R" if CS.rightBlinker else ""))),
      turn_l=round(turn_l, 2),
      turn_r=round(turn_r, 2),
      left_y=round(left_y, 3),
      right_y=round(right_y, 3),
      re_ly=round(re_ly, 3),
      re_ry=round(re_ry, 3),
      re_lconf=round(re_lconf, 2),
      re_rconf=round(re_rconf, 2),
      lane_w=round(lane_w, 3),
      inside_gap_m=round(inside_gap, 3),
      inside_shift_m=round(inside_shift, 3),
      prob=round(prob, 2),
      torque=round(float(torque), 3),
      steer_max=int(steer_max_can),
      scc_curve_kph=round(float(scc_curve_kph), 1),
      angle_deg=round(float(CS.steeringAngleDeg), 2),
      steer_pressed=bool(CS.steeringPressed),
      limited=bool(steer_limited),
    )


def _read_recent_events(diag_path: Path, limit: int = MAX_BUNDLE_EVENTS) -> list[dict]:
  records: list[dict] = []
  for candidate in (diag_path.with_suffix(diag_path.suffix + ".1"), diag_path):
    if not candidate.is_file():
      continue
    try:
      for line in candidate.read_text(encoding="utf-8", errors="replace").splitlines():
        line = line.strip()
        if not line:
          continue
        try:
          obj = json.loads(line)
          if isinstance(obj, dict):
            records.append(obj)
        except Exception:
          continue
    except Exception:
      continue
  return records[-limit:]


def _safe_param_str(params, key: str) -> str:
  try:
    if key.encode() in params.all_keys():
      val = params.get(key)
      if isinstance(val, bytes):
        return val.decode("utf-8", errors="replace")
      return str(val) if val is not None else ""
  except Exception:
    pass
  return ""


def _safe_param_int(params, key: str, default: int = -1) -> int:
  try:
    if key.encode() in params.all_keys():
      val = params.get(key, return_default=True)
      if isinstance(val, bool):
        return int(val)
      if isinstance(val, int):
        return val
      if val is not None:
        return int(val)
  except Exception:
    pass
  return default


def build_k3_diag_bundle(params, diag_path: Path = DEFAULT_DIAG_PATH, CP=None) -> dict:
  """Build a sanitized technical JSON bundle (never includes VIN, GPS, tokens, or emails)."""
  route = _safe_param_str(params, "CurrentRoute")
  if "/" in route:
    route = route.split("/", 1)[-1]
  elif "--" in route and len(route.split("--")[0]) > 8:
    parts = route.split("--")
    route = "--".join(parts[-2:])

  car_summary: dict = {}
  if CP is not None:
    car_summary = {
      "carFingerprint": str(CP.carFingerprint),
      "brand": str(CP.brand),
      "wheelbase": round(float(CP.wheelbase), 3),
      "steerRatio": round(float(CP.steerRatio), 3),
      "pcmCruise": bool(CP.pcmCruise),
      "openpilotLongitudinalControl": bool(CP.openpilotLongitudinalControl),
      "passive": bool(CP.passive),
      "fingerprintSource": str(CP.fingerprintSource),
      "fuzzyFingerprint": bool(CP.fuzzyFingerprint),
      "flags": int(CP.flags),
      "safetyModel": str(CP.safetyConfigs[0].safetyModel) if len(CP.safetyConfigs) else "none",
      "safetyParam": int(CP.safetyConfigs[0].safetyParam) if len(CP.safetyConfigs) else -1,
    }

  events = _read_recent_events(Path(diag_path))
  return {
    "schema": "k3_diag_v1",
    "generated_utc": datetime.datetime.now(datetime.UTC).strftime("%Y-%m-%dT%H:%M:%SZ"),
    "git_branch": _safe_param_str(params, "GitBranch"),
    "git_commit": _safe_param_str(params, "GitCommit")[:12],
    "version": _safe_param_str(params, "Version"),
    "route_segment": route,
    "settings": {
      "openpilot_enabled": bool(_safe_param_int(params, "OpenpilotEnabledToggle", 0)),
      "alpha_long_enabled": bool(_safe_param_int(params, "AlphaLongitudinalEnabled", 0)),
      "is_metric": bool(_safe_param_int(params, "IsMetric", 1)),
      "k3_mads_enabled": bool(_safe_param_int(params, "K3LfaEnabled", 0)),
      "k3_mads_brake_mode": _safe_param_int(params, "K3MadsBrakeMode", 0),
      "k3_curve_margin_mode": _safe_param_int(params, "K3CurveMarginMode", 1),
      "k3_steer_max_mode": _safe_param_int(params, "K3SteerMaxMode", 1),
      "k3_scc_curve_mode": _safe_param_int(params, "K3SccCurveMode", 1),
      "k3_long_mode": _safe_param_int(params, "K3LongMode", 0),
    },
    "car": car_summary,
    "event_count": len(events),
    "events": events,
  }


def shorten_upload_url(url: str) -> str:
  parsed = urlparse(url.strip())
  if parsed.netloc and parsed.path:
    return f"{parsed.netloc}{parsed.path.rstrip('/')}"
  return url.strip()[:36]


def upload_k3_diag_bundle(params, diag_path: Path = DEFAULT_DIAG_PATH, CP=None,
                          session=None) -> tuple[bool, str, str]:
  """Upload sanitized K3 diagnostic bundle over HTTPS and return (ok, short_code, url_or_error)."""
  get_diag_writer().flush(timeout=0.5)
  bundle = build_k3_diag_bundle(params, diag_path=diag_path, CP=CP)
  payload = json.dumps(bundle, indent=2, ensure_ascii=True)
  http = session or requests

  custom_url = _safe_param_str(params, "K3LogUploadUrl").strip()
  attempts = []
  if custom_url:
    attempts.append(("custom", lambda: http.post(custom_url, data=payload.encode("utf-8"),
                                                 headers={"Content-Type": "application/json"}, timeout=UPLOAD_TIMEOUT_S)))
  attempts.extend([
    ("paste.rs", lambda: http.post("https://paste.rs/", data=payload.encode("utf-8"), timeout=UPLOAD_TIMEOUT_S)),
    ("dpaste.com", lambda: http.post("https://dpaste.com/api/v2/",
                                     data={"content": payload, "syntax": "json", "expiry_days": 7},
                                     timeout=UPLOAD_TIMEOUT_S)),
  ])

  last_err = "Please check Wi-Fi / 4G connection"
  for name, fn in attempts:
    try:
      resp = fn()
      if resp.status_code in (200, 201):
        url = resp.text.strip().splitlines()[0].strip()
        if not url.startswith("http"):
          url = custom_url or name
        short = shorten_upload_url(url)
        try:
          if b"K3LastLogUrl" in params.all_keys():
            params.put("K3LastLogUrl", short, block=True)
        except Exception:
          pass
        cloudlog.event("k3_diag_uploaded", provider=name, short=short, event_count=bundle["event_count"])
        return True, short, url
      last_err = f"{name} HTTP {resp.status_code}"
    except requests.exceptions.Timeout:
      last_err = f"{name} timed out"
    except Exception as e:
      last_err = f"{name}: {type(e).__name__}"

  return False, "upload failed", last_err
