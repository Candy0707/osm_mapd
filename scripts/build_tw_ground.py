#!/usr/bin/env python3
from __future__ import annotations

import argparse
import csv
import gzip
import hashlib
import io
import os
import re
import struct
import sys
import urllib.request
import zipfile

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from build_tw_roads import HEADER, POINT, WAY  # noqa: E402

DTM_INDEX_URL = ("https://opdadm.moi.gov.tw/api/v1/no-auth/resource/api/dataset/B6219841-E247-4743-958D-77FB61067092/"
                 "resource/D788C60B-33CB-4A84-A438-EC6E8B7060F1/download")
NO_GROUND = -32768
ZONE119 = ("澎湖", "金門", "連江", "馬祖")
CELL = 20.0


def log(*a):
  print(*a, flush=True)


def read_points(roads_gz: str) -> tuple[np.ndarray, np.ndarray, bytes]:
  data = open(roads_gz, "rb").read()
  raw = gzip.decompress(data)
  h = HEADER.unpack_from(raw, 0)
  n_ways, n_pts = h[3], h[4]
  o = HEADER.size + n_ways * WAY.size
  arr = np.frombuffer(raw, dtype=np.dtype([("lat", "<i4"), ("lon", "<i4"), ("f", "u1")]), count=n_pts, offset=o)
  assert POINT.size == 9
  return arr["lat"] / 1e7, arr["lon"] / 1e7, hashlib.sha256(data).digest()[:4]


# ------------------------------------------------------------------ DTM 讀取
def _parse_asc(text: str):
  hdr = {}
  lines = text.splitlines()
  i = 0
  while i < len(lines) and re.match(r"^[A-Za-z_]+\s", lines[i]):
    k, v = lines[i].split()[:2]
    hdr[k.lower()] = float(v)
    i += 1
  nc, nr, cs = int(hdr["ncols"]), int(hdr["nrows"]), hdr["cellsize"]
  x0 = hdr.get("xllcorner", hdr.get("xllcenter", 0) - cs / 2)
  y0 = hdr.get("yllcorner", hdr.get("yllcenter", 0) - cs / 2)
  nd = hdr.get("nodata_value", -9999)
  z = np.array(" ".join(lines[i:]).split(), dtype=np.float32).reshape(nr, nc)[::-1]  # 由南往北
  z[z == nd] = np.nan
  ys, xs = np.mgrid[0:nr, 0:nc]
  return (x0 + (xs + 0.5) * cs).ravel(), (y0 + (ys + 0.5) * cs).ravel(), z.ravel()


def _parse_xyz(text: str):
  vals = np.array(re.findall(r"-?\d+(?:\.\d+)?", text), dtype=np.float64)
  # 只取每行三個數字的檔：長度須為 3 的倍數
  if len(vals) < 3:
    return None
  vals = vals[: len(vals) // 3 * 3].reshape(-1, 3)
  a, b, h = vals[:, 0], vals[:, 1], vals[:, 2]
  if np.median(a) > 1_000_000:  # 第一欄是 N（TWD97 N 約 2.4e6～2.9e6，E 約 1.5e5～3.6e5）
    a, b = b, a
  return a, b, h


def read_grid(name: str, blob: bytes):
  """回傳 (E, N, H) 陣列；不認得的格式回傳 None"""
  try:
    text = blob.decode("utf-8")
  except UnicodeDecodeError:
    text = blob.decode("cp950", errors="ignore")
  head = text[:200].lower()
  if "ncols" in head:
    return _parse_asc(text)
  # 跳過表頭行（非數字開頭）
  body = "\n".join(l for l in text.splitlines() if l[:1].isdigit() or l[:1] in "-.")
  return _parse_xyz(body)


def iter_dtm_files(paths):
  """(檔名, 原始 zip / 檔案名稱, bytes)，zip 會遞迴展開"""
  for p in paths:
    if p.lower().endswith(".zip"):
      with zipfile.ZipFile(p) as z:
        for info in z.infolist():
          if info.is_dir():
            continue
          blob = z.read(info)
          if info.filename.lower().endswith(".zip"):
            with zipfile.ZipFile(io.BytesIO(blob)) as z2:
              for i2 in z2.infolist():
                if not i2.is_dir():
                  yield i2.filename, os.path.basename(p), z2.read(i2)
          else:
            yield info.filename, os.path.basename(p), blob
    else:
      yield os.path.basename(p), os.path.basename(p), open(p, "rb").read()


# ------------------------------------------------------------------ 取樣
def sample(lat, lon, ground, files, transformers):
  """把每一份 DTM 檔（一個縣市 / 一幅）做成規則格網，對落在範圍內、還沒有高程的道路點做雙線性內插"""
  for fname, src, blob in files:
    if "schema" in (src + fname).lower():
      continue
    g = read_grid(fname, blob)
    if g is None:
      continue
    e, n, h = (np.asarray(x, dtype=np.float64) for x in g)
    ok = np.isfinite(h)
    e, n, h = e[ok], n[ok], h[ok]
    if len(h) == 0:
      continue
    zone = 119 if any(k in src + fname for k in ZONE119) else 121
    tf = transformers[zone]
    e0, n0 = e.min(), n.min()
    ix = np.rint((e - e0) / CELL).astype(np.int64)
    iy = np.rint((n - n0) / CELL).astype(np.int64)
    grid = np.full((iy.max() + 1, ix.max() + 1), np.nan, dtype=np.float32)
    grid[iy, ix] = h
    # 道路點 → TM2
    todo = np.flatnonzero(ground == NO_GROUND)
    if len(todo) == 0:
      break
    pe, pn = tf(lon[todo], lat[todo])
    pe, pn = np.asarray(pe), np.asarray(pn)
    fx = (pe - e0) / CELL
    fy = (pn - n0) / CELL
    inside = (fx >= 0) & (fy >= 0) & (fx < grid.shape[1] - 1) & (fy < grid.shape[0] - 1)
    if not inside.any():
      continue
    idx = todo[inside]
    fx, fy = fx[inside], fy[inside]
    x0, y0 = np.floor(fx).astype(np.int64), np.floor(fy).astype(np.int64)
    dx, dy = fx - x0, fy - y0
    z00, z10 = grid[y0, x0], grid[y0, x0 + 1]
    z01, z11 = grid[y0 + 1, x0], grid[y0 + 1, x0 + 1]
    z = z00 * (1 - dx) * (1 - dy) + z10 * dx * (1 - dy) + z01 * (1 - dx) * dy + z11 * dx * dy
    good = np.isfinite(z)
    ground[idx[good]] = np.clip(np.rint(z[good] * 10), -32767, 32767).astype(np.int16)
    log(f"  {src}/{fname}：{len(h)} 格點，填入 {int(good.sum())} 個道路點")


def make_transformers():
  from pyproj import Transformer
  out = {}
  for zone, epsg in ((121, 3826), (119, 3825)):
    t = Transformer.from_crs("EPSG:4326", f"EPSG:{epsg}", always_xy=True)
    out[zone] = lambda lo, la, t=t: t.transform(lo, la)
  return out


def download_all(cache: str) -> list[str]:
  os.makedirs(cache, exist_ok=True)
  req = urllib.request.Request(DTM_INDEX_URL, headers={"User-Agent": "osm_mapd-dtm/1.0"})
  text = urllib.request.urlopen(req, timeout=60).read().decode("utf-8-sig")
  rows = list(csv.DictReader(io.StringIO(text)))
  out = []
  for r in rows:
    url = (r.get("連結網址") or "").strip()
    name = (r.get("圖資名稱") or "").strip()
    if not url:
      continue
    path = os.path.join(cache, re.sub(r"[^\w.\-]", "_", name) + ".zip")
    if not os.path.exists(path):
      log(f"下載 {name}")
      req = urllib.request.Request(url, headers={"User-Agent": "osm_mapd-dtm/1.0"})
      with urllib.request.urlopen(req, timeout=600) as resp, open(path + ".tmp", "wb") as f:
        while chunk := resp.read(1 << 20):
          f.write(chunk)
      os.replace(path + ".tmp", path)
    out.append(path)
  return out


def main(argv=None) -> int:
  ap = argparse.ArgumentParser(description="tw_roads 道路點地面高程（DTM 20 m）")
  ap.add_argument("--roads", required=True, help="tw_roads.bin.gz")
  ap.add_argument("--dtm-dir", help="DTM zip / 檔案資料夾")
  ap.add_argument("--download", action="store_true", help="從 data.gov.tw 178729 下載")
  ap.add_argument("--cache", default="dtm_cache")
  ap.add_argument("--out", default=None, help="預設與 --roads 同目錄的 tw_roads_ground.bin.gz")
  a = ap.parse_args(argv)

  lat, lon, sha4 = read_points(a.roads)
  ground = np.full(len(lat), NO_GROUND, dtype=np.int16)
  if a.download:
    paths = download_all(a.cache)
  elif a.dtm_dir:
    paths = sorted(os.path.join(a.dtm_dir, f) for f in os.listdir(a.dtm_dir))
  else:
    ap.error("需要 --dtm-dir 或 --download")
  log(f"道路點 {len(lat)}，DTM 檔 {len(paths)}")
  sample(lat, lon, ground, iter_dtm_files(paths), make_transformers())
  known = int((ground != NO_GROUND).sum())
  out = a.out or os.path.join(os.path.dirname(os.path.abspath(a.roads)), "tw_roads_ground.bin.gz")
  raw = b"TWGH" + struct.pack("<HHI", 1, 0, len(lat)) + sha4 + ground.astype("<i2").tobytes()
  with open(out, "wb") as f:
    f.write(gzip.compress(raw, 9, mtime=0))
  log(f"完成：{out}，有高程的點 {known}/{len(lat)}（{known / max(1, len(lat)) * 100:.1f}%）")
  return 0 if known > 0 else 1


if __name__ == "__main__":
  sys.exit(main())
