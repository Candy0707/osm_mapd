#!/usr/bin/env python3
"""CandyPilot osm_mapd 啟動與 cereal (gpsLocationIns -> liveMapDataSP) 橋接器。

掛載位置：openpilot/sunnypilot/osm_mapd/sunnypilot_bridge/osm_mapd_launcher.py
職責：
1. 檢查並啟動編譯好的 Go ARM64 靜態執行檔（若不存在則自動由 GitHub Releases bin-latest 下載）。
2. 透過 CandyPilot 原生 cereal SubMaster 訂閱 `gpsLocationIns`。
3. 經由 /dev/shm/osm_mapd_cereal.sock 零磁碟 I/O 傳遞給 Go 引擎，
   並無論 GPS 是否有定位或更新，固定以 10 Hz 發佈原生 Cap'n Proto `liveMapDataSP`（以 `valid` 控制有效性）。

Author: Candy
"""
from __future__ import annotations

import hashlib
import json
import os
import platform
import shutil
import signal
import socket
import subprocess
import sys
import time
import urllib.request
from pathlib import Path
from typing import Any

import openpilot.cereal.messaging as messaging
from openpilot.common.params import Params

SOCKET_PATH = "/dev/shm/osm_mapd_cereal.sock"
DATA_DIR = Path("/data/media/0/osm_mapd")
MODULE_ROOT = Path(__file__).resolve().parent.parent
BIN_DIR = MODULE_ROOT / "bin"

def resolve_binary_path() -> Path:
  """依目前 CPU 架構尋找對應的 Go 靜態執行檔。"""
  arch = platform.machine().lower()
  if arch in ("aarch64", "arm64"):
    return BIN_DIR / "osm_mapd-linux-arm64"
  return BIN_DIR / "osm_mapd-linux-amd64"


def file_sha256(path: Path) -> str:
  """計算本機檔案的 SHA-256 雜湊值。"""
  h = hashlib.sha256()
  with path.open("rb") as f:
    for chunk in iter(lambda: f.read(65536), b""):
      h.update(chunk)
  return h.hexdigest().lower()


def fetch_remote_sha256(github_repo: str, filename: str, timeout_sec: float = 5.0) -> str:
  """從 GitHub Releases (bin-latest) 取得 SHA256SUMS.txt 內對應執行檔的雜湊值。"""
  sums_url = f"https://github.com/{github_repo}/releases/download/bin-latest/SHA256SUMS.txt"
  req = urllib.request.Request(sums_url, headers={"User-Agent": "CandyPilot-osm_mapd/1.0"})
  with urllib.request.urlopen(req, timeout=timeout_sec) as resp:
    text = resp.read().decode("utf-8", errors="replace")
  for line in text.splitlines():
    parts = line.strip().split()
    if len(parts) >= 2 and Path(parts[1].lstrip("*")).name == filename:
      return parts[0].lower()
  return ""


def ensure_binary(github_repo: str) -> Path:
  """檢查本機執行檔與 GitHub Releases (bin-latest) SHA256 是否一致，不同時自動下載更新；離線時沿用本機版本。"""
  bin_path = resolve_binary_path()
  has_local = bin_path.exists() and os.access(bin_path, os.X_OK)

  remote_sha = ""
  try:
    remote_sha = fetch_remote_sha256(github_repo, bin_path.name)
  except Exception:
    # 離線或連線逾時時，若本機已有執行檔則直接沿用
    if has_local:
      return bin_path

  if has_local:
    if not remote_sha or file_sha256(bin_path) == remote_sha:
      return bin_path

  BIN_DIR.mkdir(parents=True, exist_ok=True)
  url = f"https://github.com/{github_repo}/releases/download/bin-latest/{bin_path.name}"
  tmp_path = bin_path.with_suffix(".tmp")
  try:
    req = urllib.request.Request(url, headers={"User-Agent": "CandyPilot-osm_mapd/1.0"})
    with urllib.request.urlopen(req, timeout=30.0) as resp, tmp_path.open("wb") as out:
      shutil.copyfileobj(resp, out)
    if remote_sha and file_sha256(tmp_path) != remote_sha:
      raise RuntimeError(f"下載檔案 SHA256 驗證失敗 ({bin_path.name})")
    os.chmod(tmp_path, 0o755)
    tmp_path.replace(bin_path)
  except Exception as exc:
    tmp_path.unlink(missing_ok=True)
    if has_local:
      return bin_path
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


def publish_live_map_data_sp(pm: Any, payload: dict[str, Any], valid: bool) -> None:
  """將 Go 引擎回傳的 JSON 結果寫入原生 Cap'n Proto `liveMapDataSP` 並發佈。

  同時相容巢狀子結構（turnSpeed / trafficLightAhead / stopSignAhead / speedCameraAhead /
  trafficIncidentAhead / curvature）與舊版扁平欄位，並透過 `dat.valid` 控制資料有效性。
  """
  dat = messaging.new_message("liveMapDataSP")
  dat.valid = valid
  m = dat.liveMapDataSP

  # --- CandyPilot 既有欄位 (@0 ~ @5) ---
  assign_if_exists(m, "speedLimitValid", bool(payload.get("speed_limit_valid", False)))
  assign_if_exists(m, "speedLimit", float(payload.get("speed_limit", 0.0)))
  assign_if_exists(m, "speedLimitAheadValid", bool(payload.get("speed_limit_ahead_valid", False)))
  assign_if_exists(m, "speedLimitAhead", float(payload.get("speed_limit_ahead", 0.0)))
  assign_if_exists(m, "speedLimitAheadDistance", float(payload.get("speed_limit_ahead_distance", 0.0)))

  road_name = str(payload.get("current_road_name", ""))
  assign_if_exists(m, "roadName", road_name)
  assign_if_exists(m, "currentRoadName", road_name)
  assign_if_exists(m, "ref", str(payload.get("ref", "")))

  # --- 彎道速限 (turnSpeed 子結構或扁平欄位) ---
  ts_target = m.turnSpeed if hasattr(m, "turnSpeed") else m
  assign_if_exists(ts_target, "turnSpeedLimitValid", bool(payload.get("turn_speed_limit_valid", False)))
  assign_if_exists(ts_target, "turnSpeedLimit", float(payload.get("turn_speed_limit", 0.0)))
  assign_if_exists(ts_target, "turnSpeedLimitEndDistance", float(payload.get("turn_speed_limit_end_distance", 0.0)))
  assign_if_exists(ts_target, "turnSpeedLimitSign", int(payload.get("turn_speed_limit_sign", 0)))

  # --- 紅綠燈 (trafficLightAhead 子結構或扁平欄位) ---
  tl_target = m.trafficLightAhead if hasattr(m, "trafficLightAhead") else m
  assign_if_exists(tl_target, "trafficLightAheadValid", bool(payload.get("traffic_light_ahead_valid", False)))
  assign_if_exists(tl_target, "trafficLightAheadDistance", float(payload.get("traffic_light_ahead_distance", 0.0)))

  # --- 停止牌 (stopSignAhead 子結構或扁平欄位) ---
  ss_target = m.stopSignAhead if hasattr(m, "stopSignAhead") else m
  assign_if_exists(ss_target, "stopSignAheadValid", bool(payload.get("stop_sign_ahead_valid", False)))
  assign_if_exists(ss_target, "stopSignAheadDistance", float(payload.get("stop_sign_ahead_distance", 0.0)))

  # --- 測速照相 (speedCameraAhead 子結構或扁平欄位) ---
  sc_target = m.speedCameraAhead if hasattr(m, "speedCameraAhead") else m
  assign_if_exists(sc_target, "speedCameraAheadValid", bool(payload.get("speed_camera_ahead_valid", False)))
  assign_if_exists(sc_target, "speedCameraAheadDistance", float(payload.get("speed_camera_ahead_distance", 0.0)))
  assign_if_exists(sc_target, "speedCameraAheadSpeedLimit", float(payload.get("speed_camera_ahead_speed_limit", 0.0)))
  assign_if_exists(sc_target, "speedCameraAheadType", int(payload.get("speed_camera_ahead_type", 0)))

  # --- 即時路況 (trafficIncidentAhead 子結構或扁平欄位) ---
  ti_target = m.trafficIncidentAhead if hasattr(m, "trafficIncidentAhead") else m
  assign_if_exists(ti_target, "trafficIncidentAheadValid", bool(payload.get("traffic_incident_ahead_valid", False)))
  assign_if_exists(ti_target, "trafficIncidentAheadDistance", float(payload.get("traffic_incident_ahead_distance", 0.0)))
  assign_if_exists(ti_target, "trafficIncidentAheadType", str(payload.get("traffic_incident_ahead_type", "")))
  assign_if_exists(ti_target, "trafficLiveSpeedMps", float(payload.get("traffic_live_speed_mps", 0.0)))

  # --- 曲率 (curvature 子結構或扁平欄位) ---
  cv_target = m.curvature if hasattr(m, "curvature") else m
  assign_if_exists(cv_target, "currentCurvature", float(payload.get("current_curvature", 0.0)))
  assign_if_exists(cv_target, "maxUpcomingCurvature", float(payload.get("max_upcoming_curvature", 0.0)))
  if hasattr(cv_target, "upcomingCurvatures") and payload.get("upcoming_curvatures"):
    cv_target.upcomingCurvatures = [float(v) for v in payload["upcoming_curvatures"]]
  if hasattr(cv_target, "upcomingCurvatureDistances") and payload.get("upcoming_curvature_distances"):
    cv_target.upcomingCurvatureDistances = [float(v) for v in payload["upcoming_curvature_distances"]]

  pm.send("liveMapDataSP", dat)


def main() -> None:
  params = Params()
  github_repo = params.get("OsmMapdGithubRepo", return_default=True)
  gps_service = params.get("OsmMapdGpsService", return_default=True)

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

  last_payload: dict[str, Any] = {}
  is_valid = False

  try:
    while proc.poll() is None:
      sm.update(100)  # 10 Hz 固定節奏

      if sm.updated[gps_service]:
        gps = sm[gps_service]
        if gps.hasFix:
          req = {
            "latitude": float(gps.latitude),
            "longitude": float(gps.longitude),
            "altitude": float(gps.altitude),
            "speed": float(gps.speed),
            "bearing_deg": float(gps.bearingDeg),
            "horizontal_accuracy": float(gps.horizontalAccuracy),
            "bearing_accuracy_deg": float(gps.bearingAccuracyDeg),
            "has_fix": True,
          }
          sock.sendall((json.dumps(req) + "\n").encode("utf-8"))
          line = sock_file.readline()
          if not line:
            break
          last_payload = json.loads(line)
          is_valid = True
        else:
          last_payload = {}
          is_valid = False
      elif not sm.alive[gps_service]:
        last_payload = {}
        is_valid = False

      publish_live_map_data_sp(pm, last_payload, valid=is_valid)
  finally:
    try:
      sock.close()
    except OSError:
      pass
    if proc.poll() is None:
      proc.terminate()
      try:
        proc.wait(timeout=5)
      except subprocess.TimeoutExpired:
        proc.kill()
        proc.wait(timeout=2)


if __name__ == "__main__":
  main()
