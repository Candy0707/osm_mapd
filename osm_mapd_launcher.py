#!/usr/bin/env python3
"""CandyPilot osm_mapd 啟動與 cereal (gpsLocationIns -> liveMapDataSP) 橋接器。

掛載位置：openpilot/sunnypilot/osm_mapd/osm_mapd_launcher.py
職責：
1. 檢查並啟動編譯好的 Go ARM64 靜態執行檔（若不存在或遠端 SHA256 更新則自動由 GitHub Releases bin-latest 下載）。
2. 透過 CandyPilot 原生 cereal SubMaster 訂閱 `gpsLocationIns`（傳遞完整慣導融合欄位給 Go 引擎）。
3. 經由 /dev/shm/osm_mapd_cereal.sock 零磁碟 I/O 傳遞給 Go 引擎，
   並以事件同步發佈原生 Cap'n Proto `liveMapDataSP`（以 `msg.valid` 控制有效性）。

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
from openpilot.common.hardware.hw import Paths

SOCKET_PATH = "/dev/shm/osm_mapd_cereal.sock"
MODULE_ROOT = Path(__file__).resolve().parent
DATA_DIR = Path(Paths.mapd_root()) / "offline"
BIN_DIR = DATA_DIR / "bin"

_bin_init_done = False
_last_bin_retry = 0.0
_prev_update_check = False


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


def ensure_binary(github_repo: str, allow_download: bool = True) -> Path:
  """檢查本機執行檔與 GitHub Releases (bin-latest) SHA256 是否一致，不同時自動下載更新；離線時沿用本機版本。"""
  global _bin_init_done
  bin_path = resolve_binary_path()
  has_local = bin_path.exists() and os.access(bin_path, os.X_OK)
  if has_local and not allow_download:
    return bin_path

  remote_sha = ""
  try:
    remote_sha = fetch_remote_sha256(github_repo, bin_path.name)
  except Exception:
    # 離線或連線逾時時，若本機已有執行檔則直接沿用
    if has_local:
      return bin_path

  if has_local:
    if not remote_sha:
      return bin_path
    if file_sha256(bin_path) == remote_sha:
      _bin_init_done = True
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
    _bin_init_done = True
  except Exception as exc:
    tmp_path.unlink(missing_ok=True)
    if has_local:
      return bin_path
    raise RuntimeError(
      f"找不到 {bin_path} 且自動下載失敗 ({url}): {exc}。"
      f"請先執行 make build-arm64 或確認 GitHub Release 已發佈。"
    ) from exc
  return bin_path


def check_binary_update(params: Params, github_repo: str) -> bool:
  """未初始化完成時每 60 秒 retry 比對/下載，或由 OsmDbUpdatesCheck 觸發；有替換新 binary 回傳 True。"""
  global _bin_init_done, _last_bin_retry, _prev_update_check
  cur = params.get_bool("OsmDbUpdatesCheck")
  manual = cur and not _prev_update_check
  _prev_update_check = cur

  now = time.monotonic()
  if manual:
    _bin_init_done = False
  elif _bin_init_done or now - _last_bin_retry < 60.0:
    return False

  _last_bin_retry = now
  bin_path = resolve_binary_path()
  old_sha = file_sha256(bin_path) if bin_path.exists() else ""
  ensure_binary(github_repo)
  return bin_path.exists() and file_sha256(bin_path) != old_sha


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
  """將 Go 引擎回傳的 JSON 結果寫入原生 Cap'n Proto `liveMapDataSP` 並發佈。"""
  msg = messaging.new_message("liveMapDataSP")
  msg.valid = valid
  liveMap = msg.liveMapDataSP

  # --- 既有欄位 (@0 ~ @6) ---
  assign_if_exists(liveMap, "speedLimitValid", bool(payload.get("speed_limit_valid", False)))
  assign_if_exists(liveMap, "speedLimit", float(payload.get("speed_limit", 0.0)))
  assign_if_exists(liveMap, "speedLimitAheadValid", bool(payload.get("speed_limit_ahead_valid", False)))
  assign_if_exists(liveMap, "speedLimitAhead", float(payload.get("speed_limit_ahead", 0.0)))
  assign_if_exists(liveMap, "speedLimitAheadDistance", float(payload.get("speed_limit_ahead_distance", 0.0)))

  assign_if_exists(liveMap, "roadName", str(payload.get("roadName", payload.get("road_name", ""))))
  assign_if_exists(liveMap, "ref", str(payload.get("ref", "")))

  # --- 紅綠燈 ---
  tl_target = liveMap.trafficLightAhead
  assign_if_exists(tl_target, "valid", bool(payload.get("traffic_light_ahead_valid", False)))
  assign_if_exists(tl_target, "distance", float(payload.get("traffic_light_ahead_distance", 0.0)))

  # --- 停止牌 ---
  ss_target = liveMap.stopSignAhead
  assign_if_exists(ss_target, "valid", bool(payload.get("stop_sign_ahead_valid", False)))
  assign_if_exists(ss_target, "distance", float(payload.get("stop_sign_ahead_distance", 0.0)))

  # --- 測速照相 ---
  sc_target = liveMap.speedCameraAhead
  assign_if_exists(sc_target, "valid", bool(payload.get("speed_camera_ahead_valid", False)))
  assign_if_exists(sc_target, "distance", float(payload.get("speed_camera_ahead_distance", 0.0)))
  assign_if_exists(sc_target, "speedLimit", float(payload.get("speed_camera_ahead_speed_limit", 0.0)))
  assign_if_exists(sc_target, "type", str(payload.get("speed_camera_ahead_type", "")))

  # --- 即時路況事件 ---
  ti_target = liveMap.trafficIncidentAhead
  assign_if_exists(ti_target, "valid", bool(payload.get("traffic_incident_ahead_valid", False)))
  assign_if_exists(ti_target, "distance", float(payload.get("traffic_incident_ahead_distance", 0.0)))
  assign_if_exists(ti_target, "type", str(payload.get("traffic_incident_ahead_type", "")))
  assign_if_exists(ti_target, "description", str(payload.get("traffic_incident_ahead_description", "")))

  # --- 前方道路幾何與曲率陣列（roadPath: 0..200m 每 10m 一格共 21 格，車體座標系） ---
  rp = payload.get("road_path")
  if isinstance(rp, dict) and hasattr(liveMap, "roadPath"):
    rp_target = liveMap.roadPath
    assign_if_exists(rp_target, "valid", bool(rp.get("valid", False)))
    if rp.get("x"):
      rp_target.x = [float(v) for v in rp["x"]]
    if rp.get("y"):
      rp_target.y = [float(v) for v in rp["y"]]
    if rp.get("c"):
      rp_target.c = [float(v) for v in rp["c"]]
    if rp.get("t"):
      rp_target.t = [float(v) for v in rp["t"]]

  # --- 獨立 CMS 路況看板 ---
  cms_target = liveMap.cmsAhead
  assign_if_exists(cms_target, "valid", bool(payload.get("cms_valid", False)))
  assign_if_exists(cms_target, "distance", float(payload.get("cms_distance", 0.0)))
  assign_if_exists(cms_target, "type", str(payload.get("cms_type", "")))
  assign_if_exists(cms_target, "text", str(payload.get("cms_text", "")))

  # --- 獨立 VD 車流偵測 ---
  vd_target = liveMap.vdAhead
  assign_if_exists(vd_target, "valid", bool(payload.get("vd_valid", False)))
  assign_if_exists(vd_target, "distance", float(payload.get("vd_distance", 0.0)))
  assign_if_exists(vd_target, "speedMps", float(payload.get("vd_speed_mps", 0.0)))
  assign_if_exists(vd_target, "occupancy", float(payload.get("vd_occupancy", 0.0)))
  assign_if_exists(vd_target, "roadClosed", bool(payload.get("vd_road_closed", False)))

  pm.send("liveMapDataSP", msg)


def main() -> None:
  params = Params()
  github_repo = params.get("OsmMapdGithubRepo", return_default=True)
  gps_service = params.get("OsmMapdGpsService", return_default=True)

  bin_path = ensure_binary(github_repo, allow_download=False)
  proc = subprocess.Popen(
    [
      str(bin_path),
      "--data-dir", str(DATA_DIR),
      "--socket", SOCKET_PATH,
      "--regions-config", str(MODULE_ROOT / "config" / "regions.json"),
    ]
  )
  # 在 SD845 8核 上優先限定在小核 (0~3)，避免搶控制迴圈的大核 (4~7)
  try:
    total_cpus = os.cpu_count()
    if total_cpus:
      bg_cores = set(range(min(4, total_cpus)))
      os.sched_setaffinity(proc.pid, bg_cores)
  except (AttributeError, OSError):
    pass

  def _shutdown(_signum: int, _frame: Any) -> None:
    proc.terminate()
    sys.exit(0)

  signal.signal(signal.SIGINT, _shutdown)
  signal.signal(signal.SIGTERM, _shutdown)

  sm = messaging.SubMaster([gps_service], poll=gps_service)
  pm = messaging.PubMaster(["liveMapDataSP"])

  sock = connect_socket(SOCKET_PATH)
  sock_file = sock.makefile("r", encoding="utf-8")

  last_payload: dict[str, Any] = {}
  is_valid = False
  need_restart = False

  try:
    while proc.poll() is None:
      if check_binary_update(params, github_repo):
        need_restart = True
        break
      sm.update()
      if sm.updated[gps_service]:
        gps = sm[gps_service]
        if gps.hasFix:
          req = {
            "has_fix": bool(gps.hasFix),
            "gps_ok": bool(gps.gpsOK),
            "fused": bool(gps.fused),
            "latitude": float(gps.latitude),
            "longitude": float(gps.longitude),
            "altitude": float(gps.altitude),
            "speed": float(gps.speed),
            "bearing_deg": float(gps.bearingDeg),
            "pitch_deg": float(gps.pitchDeg),
            "horizontal_accuracy": float(gps.horizontalAccuracy),
            "vertical_accuracy": float(gps.verticalAccuracy),
            "bearing_accuracy_deg": float(gps.bearingAccuracyDeg),
            "delta_alt_15s": float(gps.deltaAlt15s),
            "road_grade_pct": float(gps.roadGradePct),
            "gps_dropout_sec": float(gps.gpsDropoutSec),
            "gps_latency_sec": float(gps.gpsLatencySec),
            "wheel_speed_scale": float(gps.wheelSpeedScale),
            "wheel_speed_offset": float(gps.wheelSpeedOffset),
            "position_error": float(gps.positionError),
          }
          sock.sendall((json.dumps(req) + "\n").encode("utf-8"))
          line = sock_file.readline()
          if not line:
            break
          last_payload = json.loads(line)
          is_valid = bool(sm.valid[gps_service])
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

  if need_restart:
    main()


if __name__ == "__main__":
  main()
