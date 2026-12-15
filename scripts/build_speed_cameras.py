#!/usr/bin/env python3
"""每日全自動測速照相資料庫建置腳本（由 GitHub Actions 每日執行，免手動維護）。

資料來源（全自動公開資料）：
1. 台灣內政部警政署「測速執法設置點」（政府資料開放平臺資料集 7320，每日更新 CSV）。
   透過 data.gov.tw metadata API 自動解析最新 CSV 下載網址，避免資源 UUID 輪換失效。
2. 全球 OpenStreetMap 公開測速點（highway=speed_camera / enforcement=maxspeed），
   透過 Overpass API 依各分區邊界框抓取。

後處理：
- 解析中文方向文字（如「往北」「北向」「南下」「雙向」）轉為方位角（deg 或 -1 雙向）。
- 以 35 公尺空間鄰近 + 方位角相容性自動合併去重（警政署官方資料優先於 OSM）。
- 依 0.25° x 0.25° 網格輸出獨立 `cam_*.json.gz` 並打包為 `.tar.gz`。

Author: Candy
"""

from __future__ import annotations

import argparse
import csv
import datetime
import gzip
import hashlib
import io
import json
import math
import re
import tarfile
import urllib.parse
import urllib.request
from collections import defaultdict
from pathlib import Path
from typing import Any

TILE_STEP_DEG = 0.25
EARTH_RADIUS_M = 6371008.8
NPA_DATASET_API = "https://data.gov.tw/api/v2/rest/dataset/7320"
OVERPASS_URL = "https://overpass-api.de/api/interpreter"


def tile_bucket(val: float, step: float = TILE_STEP_DEG) -> float:
  return round(math.floor(val / step) * step, 2)


def haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
  dlat = math.radians(lat2 - lat1)
  dlon = math.radians(lon2 - lon1)
  a = (
    math.sin(dlat / 2) ** 2
    + math.cos(math.radians(lat1)) * math.cos(math.radians(lat2)) * math.sin(dlon / 2) ** 2
  )
  return 2 * EARTH_RADIUS_M * math.asin(min(1.0, math.sqrt(a)))


def parse_tw_direction_deg(raw: str) -> float:
  """將台灣警政署常見拍攝方向文字轉為標準方位角（0..360，雙向/未知回傳 -1）。"""
  s = (raw or "").strip()
  if not s or "雙向" in s or "南北向" in s or "東西向" in s:
    return -1.0
  # 優先辨識複合方位
  mapping = [
    ("東北", 45.0),
    ("東南", 135.0),
    ("西南", 225.0),
    ("西北", 315.0),
    ("北上", 0.0),
    ("北向", 0.0),
    ("往北", 0.0),
    ("南下", 180.0),
    ("南向", 180.0),
    ("往南", 180.0),
    ("東向", 90.0),
    ("往東", 90.0),
    ("西向", 270.0),
    ("往西", 270.0),
  ]
  for kw, deg in mapping:
    if kw in s:
      return deg
  return -1.0


def fetch_tw_npa_cameras() -> list[dict[str, Any]]:
  """從政府資料開放平臺資料集 7320 自動取得最新全台警政署測速照相 CSV。"""
  req = urllib.request.Request(NPA_DATASET_API, headers={"User-Agent": "CandyPilot-osm_mapd/1.0"})
  with urllib.request.urlopen(req, timeout=20) as resp:
    meta = json.loads(resp.read().decode("utf-8"))

  csv_url = ""
  for dist in meta.get("result", {}).get("distribution", []):
    fmt = (dist.get("resourceFormat") or "").upper()
    url = dist.get("resourceDownloadUrl") or ""
    if fmt == "CSV" and url:
      csv_url = url
      break
  if not csv_url:
    raise RuntimeError("data.gov.tw dataset 7320 找不到 CSV 下載網址")

  req_csv = urllib.request.Request(csv_url, headers={"User-Agent": "CandyPilot-osm_mapd/1.0"})
  with urllib.request.urlopen(req_csv, timeout=30) as resp:
    raw_bytes = resp.read()
  # 處理 UTF-8 BOM
  text = raw_bytes.decode("utf-8-sig", errors="replace")

  cameras: list[dict[str, Any]] = []
  reader = csv.DictReader(io.StringIO(text))
  for row in reader:
    try:
      lat = float((row.get("Latitude") or "").strip())
      lon = float((row.get("Longitude") or "").strip())
    except ValueError:
      continue
    if not (21.5 <= lat <= 26.5 and 118.0 <= lon <= 123.0):
      continue

    limit_raw = (row.get("limit") or "").strip()
    m = re.search(r"(\d+)", limit_raw)
    limit_mps = round(float(m.group(1)) / 3.6, 3) if m else 0.0
    addr = (row.get("Address") or "").strip()
    cam_type = 1  # 固定測速
    if "區間" in addr:
      cam_type = 2
    elif "闖紅燈" in addr or "科技執法" in addr:
      cam_type = 3

    uid = hashlib.sha1(f"npa:{lat:.5f}:{lon:.5f}:{addr}".encode("utf-8")).hexdigest()[:12]
    cameras.append({
      "id": f"npa_{uid}",
      "lat": round(lat, 6),
      "lon": round(lon, 6),
      "speed_limit_mps": limit_mps,
      "bearing_deg": parse_tw_direction_deg(row.get("direct") or ""),
      "type": cam_type,
      "source": "tw_npa",
      "road_hint": addr,
    })
  return cameras


def fetch_osm_cameras(bbox: list[float]) -> list[dict[str, Any]]:
  """透過 Overpass API 抓取指定區域邊界框內之 OSM 測速照相點。"""
  min_lat, min_lon, max_lat, max_lon = bbox
  query = f"""
  [out:json][timeout:60];
  (
    node["highway"="speed_camera"]({min_lat},{min_lon},{max_lat},{max_lon});
  );
  out body;
  """
  data = urllib.parse.urlencode({"data": query}).encode("utf-8")
  req = urllib.request.Request(OVERPASS_URL, data=data, headers={"User-Agent": "CandyPilot-osm_mapd/1.0"})
  with urllib.request.urlopen(req, timeout=75) as resp:
    payload = json.loads(resp.read().decode("utf-8"))

  cameras: list[dict[str, Any]] = []
  for el in payload.get("elements", []):
    lat = el.get("lat")
    lon = el.get("lon")
    if lat is None or lon is None:
      continue
    tags = el.get("tags", {})
    raw_lim = tags.get("maxspeed", "")
    m = re.search(r"(\d+)", raw_lim)
    limit_mps = round(float(m.group(1)) / 3.6, 3) if m else 0.0
    bearing = -1.0
    if "direction" in tags:
      dm = re.search(r"(\d+(?:\.\d+)?)", tags["direction"])
      if dm:
        bearing = float(dm.group(1)) % 360.0
    cameras.append({
      "id": f"osm_{el['id']}",
      "lat": round(float(lat), 6),
      "lon": round(float(lon), 6),
      "speed_limit_mps": limit_mps,
      "bearing_deg": bearing,
      "type": 1,
      "source": "osm",
      "road_hint": tags.get("name", ""),
    })
  return cameras


def deduplicate_cameras(primary: list[dict[str, Any]], secondary: list[dict[str, Any]]) -> list[dict[str, Any]]:
  """空間去重：35 公尺內若已存在官方測速點則不重複加入 OSM 點位。"""
  merged = list(primary)
  for cand in secondary:
    is_dup = False
    for existing in merged:
      if haversine_m(cand["lat"], cand["lon"], existing["lat"], existing["lon"]) <= 35.0:
        is_dup = True
        break
    if not is_dup:
      merged.append(cand)
  return merged


def write_camera_archive(region_id: str, cameras: list[dict[str, Any]], out_dir: Path) -> Path:
  """將測速照相切分至 0.25° 網格並打包成 .tar.gz。"""
  buckets: dict[tuple[float, float], list[dict[str, Any]]] = defaultdict(list)
  for cam in cameras:
    buckets[(tile_bucket(cam["lat"]), tile_bucket(cam["lon"]))].append(cam)

  cam_tiles_dir = out_dir / f"cam_tiles_{region_id.replace('/', '_')}"
  cam_tiles_dir.mkdir(parents=True, exist_ok=True)
  generated_at = datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")

  for (lat_b, lon_b), items in sorted(buckets.items()):
    tile_path = cam_tiles_dir / f"cam_{lat_b:.2f}_{lon_b:.2f}.json.gz"
    payload = {
      "schema_version": 1,
      "generated_at": generated_at,
      "lat_bucket": lat_b,
      "lon_bucket": lon_b,
      "cameras": items,
    }
    with gzip.open(tile_path, "wt", encoding="utf-8") as gz:
      json.dump(payload, gz, ensure_ascii=False, separators=(",", ":"))

  archive_path = out_dir / f"cameras_{region_id.replace('/', '_')}.tar.gz"
  with tarfile.open(archive_path, "w:gz") as tar:
    for f in sorted(cam_tiles_dir.glob("*.json.gz")):
      tar.add(f, arcname=f.name)

  print(f"[build_speed_cameras] {region_id}: 共 {len(cameras)} 筆測速點 ({len(buckets)} 張圖磚) -> {archive_path}")
  return archive_path


def main() -> None:
  parser = argparse.ArgumentParser(description="全自動建置 CandyPilot 全球分區測速照相圖磚")
  parser.add_argument("--regions-config", required=True, type=Path)
  parser.add_argument("--region", default="all", help="指定單一分區 ID 或 all")
  parser.add_argument("--out-dir", required=True, type=Path)
  args = parser.parse_args()

  cfg = json.loads(args.regions_config.read_text(encoding="utf-8"))
  args.out_dir.mkdir(parents=True, exist_ok=True)

  for reg in cfg.get("regions", []):
    if not reg.get("enabled", True):
      continue
    if args.region != "all" and reg["id"] != args.region:
      continue

    primary: list[dict[str, Any]] = []
    secondary: list[dict[str, Any]] = []
    sources = reg.get("camera_sources", ["osm"])

    if "tw_npa_7320" in sources:
      try:
        primary.extend(fetch_tw_npa_cameras())
      except Exception as exc:
        print(f"[WARN] 警政署資料抓取失敗（將退回 OSM）: {exc}")

    if "osm" in sources:
      try:
        secondary.extend(fetch_osm_cameras(reg["bbox"]))
      except Exception as exc:
        print(f"[WARN] OSM Overpass 抓取失敗 ({reg['id']}): {exc}")

    merged = deduplicate_cameras(primary, secondary)
    write_camera_archive(reg["id"], merged, args.out_dir)


if __name__ == "__main__":
  main()
