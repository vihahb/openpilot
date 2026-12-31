"""Fetch and summarize Kia K3 MADS & curve telemetry from a short code, URL, SSH device, or local qlog/JSONL."""
import argparse
import json
import subprocess
from collections import Counter
from pathlib import Path

import requests

from tools.car_porting.k3_log import events as read_log_events


def resolve_urls(target: str) -> list[str]:
  target = target.strip()
  if target.startswith(("http://", "https://")):
    if "dpaste.com/" in target and not target.endswith(".txt"):
      return [target.rstrip("/") + ".txt", target]
    return [target]
  if target.startswith("paste.rs/"):
    return [f"https://{target}"]
  if target.startswith("dpaste.com/"):
    slug = target.split("dpaste.com/", 1)[1].strip("/")
    return [f"https://dpaste.com/{slug}.txt"]
  slug = target.strip("/")
  return [f"https://paste.rs/{slug}", f"https://dpaste.com/{slug}.txt"]


def load_bundle_from_text(raw: str) -> dict:
  raw = raw.strip()
  if not raw:
    raise ValueError("Empty diagnostic payload")
  if raw.startswith("{") and '"schema"' in raw[:160]:
    data = json.loads(raw)
    if isinstance(data, dict) and "events" in data:
      return data
  records = []
  for line in raw.splitlines():
    line = line.strip()
    if line.startswith("{"):
      obj = json.loads(line)
      if isinstance(obj, dict):
        records.append(obj)
  return {"schema": "k3_diag_jsonl", "event_count": len(records), "events": records}


def load_bundle_from_qlog(path: Path) -> dict:
  records = []
  for key, msg in read_log_events(path):
    if key != "logMessage" or not msg.valid:
      continue
    try:
      obj = json.loads(msg.logMessage)
    except Exception:
      continue
    ev = obj.get("event")
    if ev in ("k3_mads_diag", "k3_curve_diag"):
      rec = {k: v for k, v in obj.items() if k != "event"}
      rec["kind"] = ev
      records.append(rec)
  return {"schema": "k3_diag_qlog", "source": str(path), "event_count": len(records), "events": records}


def fetch_bundle(target: str | None = None, ssh_host: str | None = None) -> dict:
  if ssh_host:
    cmd = ["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=10", ssh_host,
           "cat /data/k3_diag.jsonl.1 /data/k3_diag.jsonl 2>/dev/null || true"]
    out = subprocess.check_output(cmd, encoding="utf-8")
    return load_bundle_from_text(out)

  if not target:
    raise ValueError("Provide a short code, URL, local file path, or --ssh host")

  local = Path(target)
  if local.is_file():
    if local.suffix in (".zst", ".bz2"):
      return load_bundle_from_qlog(local)
    return load_bundle_from_text(local.read_text(encoding="utf-8", errors="replace"))

  errors = []
  for url in resolve_urls(target):
    try:
      resp = requests.get(url, timeout=10)
      if resp.status_code == 200 and resp.text.strip():
        bundle = load_bundle_from_text(resp.text)
        bundle["fetched_from"] = url
        return bundle
      errors.append(f"{url} -> HTTP {resp.status_code}")
    except Exception as e:
      errors.append(f"{url} -> {e}")
  raise RuntimeError("Could not fetch K3 diagnostic log: " + "; ".join(errors))


def summarize_bundle(bundle: dict) -> dict:
  ev_list = bundle.get("events", [])
  mads_events = [e for e in ev_list if e.get("kind") == "k3_mads_diag"]
  curve_events = [e for e in ev_list if e.get("kind") == "k3_curve_diag"]

  lfa_actions = Counter(e.get("lfa", "UNKNOWN") for e in mads_events)
  buttons = Counter(btn for e in mads_events for btn in e.get("buttons", []))
  panda_faults = Counter(f for e in mads_events for f in e.get("p_faults", []))
  refusals = [
    {"frame": e.get("frame"), "v_kph": e.get("v_kph"), "gear": e.get("gear"),
     "brake": e.get("brake"), "p_param": e.get("p_param"), "p_allowed": e.get("p_allowed"),
     "events": e.get("events"), "alert": e.get("alert")}
    for e in mads_events if e.get("lfa") in ("REFUSE", "ENGAGE", "CANCEL")
  ]

  # In openpilot controls, +curvature is a right turn and -curvature is a left turn
  right_gaps = [e["inside_gap_m"] for e in curve_events if e.get("raw_curv", 0) > 0.0015 and e.get("inside_gap_m", 0) > 0]
  left_gaps = [e["inside_gap_m"] for e in curve_events if e.get("raw_curv", 0) < -0.0015 and e.get("inside_gap_m", 0) > 0]

  def gap_stats(vals: list[float]) -> dict | None:
    if not vals:
      return None
    return {"samples": len(vals), "min_m": round(min(vals), 3), "avg_m": round(sum(vals) / len(vals), 3)}

  return {
    "meta": {k: bundle.get(k) for k in ("schema", "generated_utc", "git_branch", "git_commit", "route_segment", "fetched_from") if bundle.get(k)},
    "settings": bundle.get("settings", {}),
    "car": bundle.get("car", {}),
    "counts": {"total": len(ev_list), "mads": len(mads_events), "curve": len(curve_events)},
    "button_edges": dict(buttons),
    "lfa_action_samples": dict(lfa_actions),
    "panda_fault_samples": dict(panda_faults),
    "key_transitions": refusals[-20:],
    "curve_inside_clearance": {
      "left_turns": gap_stats(left_gaps),
      "right_turns": gap_stats(right_gaps),
    },
  }


def main() -> None:
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("target", nargs="?", help="Short code (e.g. UPLm7), full URL, or local .jsonl/.zst path")
  parser.add_argument("--ssh", dest="ssh_host", help="Pull /data/k3_diag.jsonl directly via SSH (e.g. comma@192.168.x.x)")
  parser.add_argument("--save", type=Path, help="Optional path to save the raw downloaded JSON bundle")
  args = parser.parse_args()

  bundle = fetch_bundle(args.target, args.ssh_host)
  if args.save:
    args.save.write_text(json.dumps(bundle, indent=2, ensure_ascii=True), encoding="utf-8")
  print(json.dumps(summarize_bundle(bundle), indent=2, ensure_ascii=True))


if __name__ == "__main__":
  main()
