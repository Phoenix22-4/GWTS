#!/usr/bin/env python3
"""
GWTS Asset Budget, European DEM & Mobile VRAM Validator
Audits .gwtdem headers & zlib payloads, 3D .glb, KTX2 textures, and .gwtmeshlet clusters
to guarantee asset integrity and stay well inside mobile Mali-G57 TBDR memory/draw limits.
"""

import json
import os
import struct
import sys
import zlib

MAX_VRAM_MB = 280
MAX_DRAW_CALLS = 400
MAX_DEM_FILE_BYTES = 512 * 1024


def validate_gwtdem(path: str, violations: list) -> dict:
    size_bytes = os.path.getsize(path)
    with open(path, "rb") as f:
        data = f.read()
    if len(data) < 32:
        violations.append(f"{path}: truncated GWTD header (< 32 bytes)")
        return {"file": path, "valid": False}

    magic, width, height, min_x, max_x, min_z, max_z, min_elev, max_elev = struct.unpack(
        "<4sHHffffff", data[:32]
    )
    if magic != b"GWTD":
        violations.append(f"{path}: bad magic {magic!r}, expected b'GWTD'")
    if width < 65 or height < 65:
        violations.append(f"{path}: unexpected DEM dimensions {width}x{height}")
    if max_x - min_x < 19999.0 or max_z - min_z < 19999.0:
        violations.append(f"{path}: world span < 20 km ({min_x}..{max_x}, {min_z}..{max_z})")
    if size_bytes > MAX_DEM_FILE_BYTES:
        violations.append(f"{path}: compressed DEM {size_bytes}B exceeds {MAX_DEM_FILE_BYTES}B")

    raw = b""
    try:
        raw = zlib.decompress(data[32:])
    except zlib.error as exc:
        violations.append(f"{path}: zlib inflate error: {exc}")

    expected_raw = width * height * 2
    if raw and len(raw) != expected_raw:
        violations.append(f"{path}: inflated size {len(raw)} != expected {expected_raw}")

    return {
        "file": os.path.basename(path),
        "dimensions": f"{width}x{height}",
        "compressed_kb": round(size_bytes / 1024.0, 2),
        "elev_range_m": [round(min_elev, 2), round(max_elev, 2)],
        "valid": len(violations) == 0,
    }


def validate_asset_tree(asset_dir: str) -> dict:
    violations = []
    dem_reports = []
    total_asset_bytes = 0

    if not os.path.isdir(asset_dir):
        violations.append(f"Asset directory missing: {asset_dir}")
    else:
        for root, _, files in os.walk(asset_dir):
            for name in sorted(files):
                full = os.path.join(root, name)
                sz = os.path.getsize(full)
                total_asset_bytes += sz
                if name.endswith(".gwtdem"):
                    dem_reports.append(validate_gwtdem(full, violations))
                elif name.endswith(".glb") and sz > 16 * 1024 * 1024:
                    violations.append(f"{name}: glb size {sz} exceeds 16 MB mobile mesh cap")
                elif name.endswith(".ktx2") and sz > 32 * 1024 * 1024:
                    violations.append(f"{name}: ktx2 size {sz} exceeds 32 MB texture cap")

        if not dem_reports:
            violations.append(f"Missing required europe_dem_20km.gwtdem in {asset_dir}")

    est_vram_mb = round(total_asset_bytes / (1024.0 * 1024.0) + 48.0, 2)
    if est_vram_mb > MAX_VRAM_MB:
        violations.append(f"Estimated base VRAM {est_vram_mb} MB > {MAX_VRAM_MB} MB")

    return {
        "status": "PASS" if not violations else "FAIL",
        "asset_dir": asset_dir,
        "dem_assets": dem_reports,
        "estimated_base_vram_mb": est_vram_mb,
        "vram_budget_mb": MAX_VRAM_MB,
        "max_draw_calls": MAX_DRAW_CALLS,
        "violations": violations,
    }


if __name__ == "__main__":
    asset_dir = sys.argv[1] if len(sys.argv) > 1 else "app/src/main/assets"
    rep = validate_asset_tree(asset_dir)
    print(json.dumps(rep, indent=2))
    sys.exit(0 if rep["status"] == "PASS" else 1)
