#!/usr/bin/env python3
"""Generate a realistic European continental 20x20 km DEM asset (europe_dem_20km.gwtdem).

Inspired by Copernicus GLO-30 / EU-DEM elevation distributions:
- Grid: 513 x 513 postings over [-10000, +10000] meters X & Z (~39.0625 m resolution)
- Elevation range: [-250.0 m abyss, +2800.0 m Mont Blanc / Matterhorn Alpine peaks]
- Encoding: "GWTD" binary header + zlib-compressed uint16 delta stream
"""

import math
import os
import struct
import zlib

WIDTH = 513
HEIGHT = 513
MIN_X = -10000.0
MAX_X = 10000.0
MIN_Z = -10000.0
MAX_Z = 10000.0
MIN_ELEV = -250.0
MAX_ELEV = 2800.0


def clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else (hi if v > hi else v)


def lerp(a: float, b: float, t: float) -> float:
    return a + (b - a) * t


def smoothstep(edge0: float, edge1: float, x: float) -> float:
    if edge1 <= edge0:
        return 0.0
    t = clamp((x - edge0) / (edge1 - edge0), 0.0, 1.0)
    return t * t * (3.0 - 2.0 * t)


def hash2(ix: int, iz: int) -> float:
    n = (ix * 374761393 + iz * 668265263) & 0x7FFFFFFF
    n = (n ^ (n >> 13)) & 0x7FFFFFFF
    n = (n * 1274126177) & 0x7FFFFFFF
    n = n ^ (n >> 16)
    return (n & 0x7FFFFFFF) / 2147483647.0


def value_noise(x: float, z: float) -> float:
    ix = math.floor(x)
    iz = math.floor(z)
    fx = x - ix
    fz = z - iz
    ux = fx * fx * (3.0 - 2.0 * fx)
    uz = fz * fz * (3.0 - 2.0 * fz)
    a = hash2(ix, iz)
    b = hash2(ix + 1, iz)
    c = hash2(ix, iz + 1)
    d = hash2(ix + 1, iz + 1)
    return lerp(lerp(a, b, ux), lerp(c, d, ux), uz)


def fbm(x: float, z: float, octaves: int = 4) -> float:
    val = 0.0
    amp = 0.5
    freq = 1.0
    norm = 0.0
    for _ in range(octaves):
        val += amp * value_noise(x * freq, z * freq)
        norm += amp
        amp *= 0.5
        freq *= 2.03
    return val / norm if norm > 0.0 else 0.0


def ridged_fbm(x: float, z: float, octaves: int = 5) -> float:
    val = 0.0
    amp = 0.5
    freq = 1.0
    norm = 0.0
    for _ in range(octaves):
        n = value_noise(x * freq, z * freq)
        r = 1.0 - abs(2.0 * n - 1.0)
        val += amp * (r * r)
        norm += amp
        amp *= 0.5
        freq *= 2.11
    return val / norm if norm > 0.0 else 0.0


def coastline_x(z: float) -> float:
    return -6000.0 + math.sin(z * 0.00065) * 210.0 + math.cos(z * 0.0017) * 85.0


def peak_gauss(x: float, z: float, px: float, pz: float, sigma: float, amp: float) -> float:
    if amp <= 0.0:
        return 0.0
    dx = x - px
    dz = z - pz
    d2 = dx * dx + dz * dz
    if d2 > sigma * sigma * 6.5:
        return 0.0
    return amp * math.exp(-d2 / (2.0 * sigma * sigma))


def sample_europe_dem(x: float, z: float) -> float:
    # Base European loess/lowland relief + fluvial peneplain
    warp_x = x + (fbm(x * 0.00018 + 3.7, z * 0.00018 - 1.9, 3) - 0.5) * 900.0
    warp_z = z + (fbm(x * 0.00018 - 8.2, z * 0.00018 + 5.4, 3) - 0.5) * 900.0

    macro_hills = (fbm(warp_x * 0.00026 + 11.3, warp_z * 0.00026 - 4.7, 4) - 0.44) * 88.0
    cuesta_ridge = ridged_fbm(warp_x * 0.00038 - 2.1, warp_z * 0.00038 + 6.3, 3) * 34.0
    h = 18.0 + macro_hills + cuesta_ridge

    # Central Metro flood-plain basin
    metro_dist = math.hypot(x, z)
    if metro_dist < 1550.0:
        h = lerp(h, 14.0, 1.0 - smoothstep(750.0, 1550.0, metro_dist))

    # Piedmont + High Alps massif in South-East quadrant
    alpine_mask_x = smoothstep(2000.0, 4900.0, x)
    alpine_mask_z = smoothstep(2400.0, 5400.0, z)
    alpine_region = max(alpine_mask_x * 0.62, alpine_mask_x * alpine_mask_z)
    if alpine_region > 0.001:
        ridged = ridged_fbm(warp_x * 0.00052 + 3.1, warp_z * 0.00052 + 7.9, 5)
        spur = ridged_fbm(x * 0.0016, z * 0.0016, 3) * 195.0
        h += alpine_region * (390.0 + ridged * 1360.0 + spur)

    # Signature Alpine massifs up to 2,800 m (Mont Blanc / Matterhorn / Monte Rosa)
    h += peak_gauss(x, z, 6800.0, 7800.0, 1450.0, 2800.0 - max(h, 520.0))
    h += peak_gauss(x, z, 8400.0, 5400.0, 1300.0, 2720.0 - max(h, 520.0))
    h += peak_gauss(x, z, 5400.0, 8800.0, 1200.0, 2660.0 - max(h, 520.0))

    d_mont = math.hypot(x - 6800.0, z - 7800.0)
    if d_mont < 1600.0:
        ridge_detail = ridged_fbm(x * 0.0022, z * 0.0022, 3) * 65.0
        h = max(h, 2765.0 + ridge_detail - (d_mont * d_mont) / (1600.0 * 1600.0) * 1450.0)

    d_matt = math.hypot(x - 8400.0, z - 5400.0)
    if d_matt < 1400.0:
        ridge_detail = ridged_fbm(x * 0.0024 + 5.0, z * 0.0024, 3) * 55.0
        h = max(h, 2690.0 + ridge_detail - (d_matt * d_matt) / (1400.0 * 1400.0) * 1380.0)

    # Mont Tunnel Alpine Peak saddle: high mountain massif OVER x in [4650..5750], z near 6200,
    # with natural valley floor gently sloping on approach corridors outside portals (no circular craters!)
    if 4250.0 <= x <= 6200.0 and 5400.0 <= z <= 7000.0:
        over_ridge = math.exp(-((x - 5200.0) / 460.0) ** 2 - ((z - 6200.0) / 560.0) ** 2)
        h = max(h, 444.0 + over_ridge * 680.0)

    # Gentle valley apron leading smoothly up to West Portal (4600, 6200) -> Y=420
    if 3750.0 <= x <= 4610.0 and 5950.0 <= z <= 6450.0:
        corridor_w = 1.0 - smoothstep(32.0, 220.0, abs(z - 6200.0))
        x_w = smoothstep(3750.0, 4600.0, x)
        target_apron = lerp(240.0, 420.0, x_w)
        h = lerp(h, target_apron, corridor_w * x_w)

    # Gentle valley apron leading out of East Portal (5800, 6200) -> Y=468
    if 5790.0 <= x <= 6750.0 and 5950.0 <= z <= 6450.0:
        corridor_w = 1.0 - smoothstep(32.0, 220.0, abs(z - 6200.0))
        x_w = 1.0 - smoothstep(5800.0, 6750.0, x)
        target_apron = lerp(520.0, 468.0, x_w)
        h = lerp(h, target_apron, corridor_w * x_w)

    # Western Atlantic coastal shelf & -250 m continental slope
    coast_x = coastline_x(z)
    if x < coast_x:
        offshore = coast_x - x
        shelf_t = smoothstep(0.0, 1150.0, offshore)
        abyss_t = smoothstep(1150.0, 2550.0, offshore)
        abyss_noise = (fbm(x * 0.0018, z * 0.0018, 3) - 0.5) * 14.0
        h = -35.0 * shelf_t - 215.0 * abyss_t + abyss_noise * abyss_t
    elif x < coast_x + 500.0:
        h = lerp(1.5, max(h, 2.0), smoothstep(coast_x, coast_x + 500.0, x))

    return clamp(h, MIN_ELEV, MAX_ELEV)


def generate_dem(out_path: str) -> None:
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    deltas = bytearray(WIDTH * HEIGHT * 2)
    prev_q = 0
    min_h = 1e9
    max_h = -1e9
    elev_range = MAX_ELEV - MIN_ELEV

    idx = 0
    for iz in range(HEIGHT):
        wz = MIN_Z + (MAX_Z - MIN_Z) * (iz / (HEIGHT - 1))
        for ix in range(WIDTH):
            wx = MIN_X + (MAX_X - MIN_X) * (ix / (WIDTH - 1))
            h = sample_europe_dem(wx, wz)
            min_h = min(min_h, h)
            max_h = max(max_h, h)
            q = int(round(((h - MIN_ELEV) / elev_range) * 65535.0))
            q = max(0, min(65535, q))
            d = (q - prev_q) & 0xFFFF
            struct.pack_into("<H", deltas, idx * 2, d)
            prev_q = q
            idx += 1

    compressed = zlib.compress(bytes(deltas), level=9)
    header = struct.pack(
        "<4sHHffffff",
        b"GWTD",
        WIDTH,
        HEIGHT,
        MIN_X,
        MAX_X,
        MIN_Z,
        MAX_Z,
        MIN_ELEV,
        MAX_ELEV,
    )
    with open(out_path, "wb") as f:
        f.write(header)
        f.write(compressed)

    total_bytes = len(header) + len(compressed)
    print(
        f"Generated {out_path}: {WIDTH}x{HEIGHT} grid, "
        f"elev=[{min_h:.2f}m .. {max_h:.2f}m], "
        f"compressed={total_bytes} bytes ({len(deltas)} raw)"
    )


if __name__ == "__main__":
    generate_dem("app/src/main/assets/europe_dem_20km.gwtdem")
