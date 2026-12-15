#!/usr/bin/env python3
"""自動產生 GitHub Releases 用的 manifest.json（含檔案大小、版本號與 SHA256 校驗碼）。

Author: Candy
"""

from __future__ import annotations

import argparse
import datetime
import hashlib
import json
from pathlib import Path


def sha256_file(path: Path) -> str:
  h = hashlib.sha256()
  with path.open("rb") as f:
    for chunk in iter(lambda: f.read(1024 * 1024), b""):
      h.update(chunk)
  return h.hexdigest()


def region_id_from_filename(filename: str, prefix: str) -> str:
  stem = filename
  if stem.startswith(prefix):
    stem = stem[len(prefix):]
  if stem.endswith(".tar.gz"):
    stem = stem[:-7]
  # 將首個底線還原為階層斜線（例如 asia_taiwan -> asia/taiwan）
  parts = stem.split("_", 1)
  return "/".join(parts) if len(parts) == 2 else stem


def main() -> None:
  parser = argparse.ArgumentParser(description="產生 osm_mapd GitHub Releases manifest.json")
  parser.add_argument("--artifacts-dir", required=True, type=Path)
  parser.add_argument("--prefix", required=True, help="檔名前綴（roads_ 或 cameras_）")
  parser.add_argument("--repo", required=True, help="GitHub Repo（例如 Candy0707/osm_mapd）")
  parser.add_argument("--release-tag", required=True, help="Release Tag（maps-latest / cameras-latest）")
  parser.add_argument("--output", required=True, type=Path)
  args = parser.parse_args()

  now_utc = datetime.datetime.now(datetime.timezone.utc)
  version = now_utc.strftime("%Y%m%d")
  artifacts = []

  for f in sorted(args.artifacts_dir.glob(f"{args.prefix}*.tar.gz")):
    region_id = region_id_from_filename(f.name, args.prefix)
    artifacts.append({
      "region_id": region_id,
      "filename": f.name,
      "download_url": f"https://github.com/{args.repo}/releases/download/{args.release_tag}/{f.name}",
      "sha256": sha256_file(f),
      "size_bytes": f.stat().st_size,
      "version": version,
    })

  manifest = {
    "schema_version": 1,
    "maintainer": "Candy",
    "generated_at": now_utc.strftime("%Y-%m-%dT%H:%M:%SZ"),
    "release_tag": args.release_tag,
    "artifacts": artifacts,
  }
  args.output.write_text(json.dumps(manifest, ensure_ascii=False, indent=2), encoding="utf-8")
  print(f"[generate_manifest] 已輸出 {args.output}（共 {len(artifacts)} 個區域包）")


if __name__ == "__main__":
  main()
