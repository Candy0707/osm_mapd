#!/usr/bin/env python3
"""CandyPilot osm_mapd 啟動與 cereal (gpsLocationIns -> liveMapDataSP) 橋接器。

掛載位置：openpilot/sunnypilot/osm_mapd/sunnypilot_bridge/osm_mapd_launcher.py
職責：
1. 檢查並啟動編譯好的 Go ARM64 靜態執行檔（若不存在則可自動由 GitHub Releases 下載）。
2. 透過 CandyPilot 原生 cereal SubMaster 訂閱 `gpsLocationIns`。
3. 經由 /dev/shm/osm_mapd_cereal.sock 零磁碟 I/O 傳遞給 Go 引擎，
   再將回傳結果封裝成原生 Cap'n Proto `liveMapDataSP` 發佈至 msgq。

Author: Candy
"""

from __future__ import annotations

import json
import os
import platform
import signal
import socket
import subprocess
import sys
import time
import urllib.request
from pathlib import Path
from typing import Any

# CandyPilot 環境匯入（若於開發機無 cereal 時允許優雅提示）
try:
  import cereal.messaging as messaging
  from openpilot.common.params import Params
except ImportError:
  messaging = None  # type: ignore[assignment]
  Params = None  # type: ignore[assignment]

SOCKET_PATH = "/dev/shm/osm_mapd_cereal.sock"
DATA_DIR = Path("/data/osm_mapd")
MODULE_ROOT = Path(__file__).resolve().parent.parent
BIN_DIR = MODULE_ROOT / "bin"


def resolve_binary_path() -> Path:
  """依目前 CPU 架構尋找對應的 Go 靜態執行檔。"""
  arch = platform.machine().lower()
  if arch in ("aarch64", "arm64"):
    return BIN_DIR / "osm_mapd-linux-arm64"
  return BIN_DIR / "osm_mapd-linux-amd64"


def ensure_binary(github_repo: str) -> Path:
  """若本地尚未放置執行檔，嘗試從 GitHub Releases 下載對應架構之最新靜態二進位檔。"""
  bin_path = resolve_binary_path()
  if bin_path.exists() and os.access(bin_path, os.X_OK):
    return bin_path

  BIN_DIR.mkdir(parents=True, exist_ok=True)
  url = f"https://github.com/{github_repo}/releases/latest/download/{bin_path.name}"
  tmp_path = bin_path.with_suffix(".tmp")
  try:
    urllib.request.urlretrieve(url, tmp_path)
    os.chmod(tmp_path, 0o755)
    tmp_path.replace(bin_path)
  except Exception as exc:
    raise RuntimeError(
      f"找不到 {bin_path} 且自動下載失敗 ({url}): {exc}。"
      f"請先執行 make build-arm64 或確認 GitHub Release 已發佈。"
    ) from exc
  return bin_path


def connect_socket(path: str, timeout_sec: float = 15.0) -> socket.socket:
  """等待 Go 守護程式建立 Unix Socket 並連線。"""
  deadline = time.monotonic() + timeout_sec
  while time.monotonic() < deadline:
    if os.path.exists(path):
      try:
        sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        sock.connect(path)
        return sock
      except OSError:
        pass
    time.sleep(0.1)
  raise TimeoutError(f"連線至 osm_mapd socket 逾時: {path}")


def assign_if_exists(msg: Any, field: str, value: Any) -> None:
  """安全寫入 Cap'n Proto 欄位：若分支尚未補齊擴充欄位，自動略過不崩潰。"""
  if hasattr(msg, field):
    setattr(msg, field, value)


def publish_live_map_data_sp(pm: Any, payload: dict[str, Any]) -> None:
  """將 Go 引擎回傳的 JSON 結果寫入原生 Cap'n Proto `liveMapDataSP` 並發佈。"""
  dat = messaging.new_message("liveMapDataSP")
  m = dat.liveMapDataSP

  # --- CandyPilot 既有欄位 (@0 ~ @5) ---
  assign_if_exists(m, "speedLimitValid", bool(payload.get("speed_limit_valid", False)))
  assign_if_exists(m, "speedLimit", float(payload.get("speed_limit", 0.0)))
  assign_if_exists(m, "speedLimitAheadValid", bool(payload.get("speed_limit_ahead_valid", False)))
  assign_if_exists(m, "speedLimitAhead", float(payload.get("speed_limit_ahead", 0.0)))
  assign_if_exists(m, "speedLimitAheadDistance", float(payload.get("speed_limit_ahead_distance", 0.0)))

  # 同時相容 CandyPilot 的 roadName (@5) 與上游 sunnypilot 的 currentRoadName
  road_name = str(payload.get("current_road_name", ""))
  assign_if_exists(m, "roadName", road_name)
  assign_if_exists(m, "currentRoadName", road_name)

  # --- CandyPilot 擴充欄位 (@6 ~ @26：彎道、紅綠燈、停止牌、測速照相、即時路況、曲率) ---
  assign_if_exists(m, "turnSpeedLimitValid", bool(payload.get("turn_speed_limit_valid", False)))
  assign_if_exists(m, "turnSpeedLimit", float(payload.get("turn_speed_limit", 0.0)))
  assign_if_exists(m, "turnSpeedLimitEndDistance", float(payload.get("turn_speed_limit_end_distance", 0.0)))
  assign_if_exists(m, "turnSpeedLimitSign", int(payload.get("turn_speed_limit_sign", 0)))

  assign_if_exists(m, "lastGpsTimestamp", int(payload.get("last_gps_timestamp", 0)))
  assign_if_exists(m, "lastGpsLatitude", float(payload.get("last_gps_latitude", 0.0)))
  assign_if_exists(m, "lastGpsLongitude", float(payload.get("last_gps_longitude", 0.0)))
  assign_if_exists(m, "lastGpsSpeed", float(payload.get("last_gps_speed", 0.0)))
  assign_if_exists(m, "lastGpsBearingDeg", float(payload.get("last_gps_bearing_deg", 0.0)))
  assign_if_exists(m, "lastGpsAccuracy", float(payload.get("last_gps_accuracy", 0.0)))
  assign_if_exists(m, "lastGpsBearingAccuracyDeg", float(payload.get("last_gps_bearing_accuracy_deg", 0.0)))
  assign_if_exists(m, "ref", str(payload.get("ref", "")))

  assign_if_exists(m, "trafficLightAheadValid", bool(payload.get("traffic_light_ahead_valid", False)))
  assign_if_exists(m, "trafficLightAheadDistance", float(payload.get("traffic_light_ahead_distance", 0.0)))
  assign_if_exists(m, "stopSignAheadValid", bool(payload.get("stop_sign_ahead_valid", False)))
  assign_if_exists(m, "stopSignAheadDistance", float(payload.get("stop_sign_ahead_distance", 0.0)))

  assign_if_exists(m, "speedCameraAheadValid", bool(payload.get("speed_camera_ahead_valid", False)))
  assign_if_exists(m, "speedCameraAheadDistance", float(payload.get("speed_camera_ahead_distance", 0.0)))
  assign_if_exists(m, "speedCameraAheadSpeedLimit", float(payload.get("speed_camera_ahead_speed_limit", 0.0)))
  assign_if_exists(m, "speedCameraAheadType", int(payload.get("speed_camera_ahead_type", 0)))

  assign_if_exists(m, "trafficIncidentAheadValid", bool(payload.get("traffic_incident_ahead_valid", False)))
  assign_if_exists(m, "trafficIncidentAheadDistance", float(payload.get("traffic_incident_ahead_distance", 0.0)))
  assign_if_exists(m, "trafficIncidentAheadType", str(payload.get("traffic_incident_ahead_type", "")))
  assign_if_exists(m, "trafficLiveSpeedMps", float(payload.get("traffic_live_speed_mps", 0.0)))

  assign_if_exists(m, "currentCurvature", float(payload.get("current_curvature", 0.0)))
  assign_if_exists(m, "maxUpcomingCurvature", float(payload.get("max_upcoming_curvature", 0.0)))
  if hasattr(m, "upcomingCurvatures") and payload.get("upcoming_curvatures"):
    m.upcomingCurvatures = [float(v) for v in payload["upcoming_curvatures"]]
  if hasattr(m, "upcomingCurvatureDistances") and payload.get("upcoming_curvature_distances"):
    m.upcomingCurvatureDistances = [float(v) for v in payload["upcoming_curvature_distances"]]

  pm.send("liveMapDataSP", dat)


def main() -> None:
  if messaging is None or Params is None:
    print("[osm_mapd_launcher] 需要在 CandyPilot / openpilot 環境下執行。", file=sys.stderr)
    sys.exit(1)

  params = Params()
  github_repo = (params.get("OsmMapdGithubRepo", encoding="utf-8") or "Candy0707/osm_mapd").strip()
  gps_service = (params.get("OsmMapdGpsService", encoding="utf-8") or "gpsLocationIns").strip()

  bin_path = ensure_binary(github_repo)
  proc = subprocess.Popen(
    [
      str(bin_path),
      "--data-dir", str(DATA_DIR),
      "--socket", SOCKET_PATH,
      "--regions-config", str(MODULE_ROOT / "config" / "regions.json"),
    ]
  )

  def _shutdown(_signum: int, _frame: Any) -> None:
    proc.terminate()
    sys.exit(0)

  signal.signal(signal.SIGINT, _shutdown)
  signal.signal(signal.SIGTERM, _shutdown)

  sm = messaging.SubMaster([gps_service])
  pm = messaging.PubMaster(["liveMapDataSP"])

  sock = connect_socket(SOCKET_PATH)
  sock_file = sock.makefile("r", encoding="utf-8")

  try:
    while proc.poll() is None:
      sm.update(100)  # 10 Hz
      if not sm.updated[gps_service]:
        continue

      gps = sm[gps_service]
      req = {
        "unix_timestamp_millis": int(getattr(gps, "unixTimestampMillis", int(time.time() * 1000))),
        "latitude": float(getattr(gps, "latitude", 0.0)),
        "longitude": float(getattr(gps, "longitude", 0.0)),
        "altitude": float(getattr(gps, "altitude", 0.0)),
        "speed": float(getattr(gps, "speed", 0.0)),
        "bearing_deg": float(getattr(gps, "bearingDeg", 0.0)),
        "horizontal_accuracy": float(getattr(gps, "horizontalAccuracy", 5.0)),
        "bearing_accuracy_deg": float(getattr(gps, "bearingAccuracyDeg", 5.0)),
        "has_fix": bool(getattr(gps, "hasFix", True)),
      }
      sock.sendall((json.dumps(req) + "\n").encode("utf-8"))
      line = sock_file.readline()
      if not line:
        break
      publish_live_map_data_sp(pm, json.loads(line))
  finally:
    sock.close()
    proc.terminate()
    proc.wait(timeout=5)


if __name__ == "__main__":
  main()
