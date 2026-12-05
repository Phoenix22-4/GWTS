#!/usr/bin/env python3
"""Generate a realistic European continental 64x64 km DEM asset (europe_dem_20km.gwtdem).

Inspired by Copernicus GLO-30 / EU-DEM elevation distributions:
- Grid: 513 x 513 postings over [-32000, +32000] meters X & Z (125.0 m resolution + bicubic C++ micro-relief)
- Elevation range: [-250.0 m abyss, +2800.0 m Mont Blanc / Matterhorn Alpine peaks]
- Encoding: "GWTD" binary header + zlib-compressed uint16 delta stream
"""

import math
import os
import struct
import zlib

WIDTH = 513
HEIGHT = 513
MIN_X = -32000.0
MAX_X = 32000.0
MIN_Z = -32000.0
MAX_Z = 32000.0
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
    po_valley_fade = smoothstep(14500.0, 21500.0, z)
    zurich_basin = math.exp(-((x - 14200.0) ** 2 + (z - 12800.0) ** 2) / (2600.0 ** 2))
    alpine_region *= (1.0 - 0.78 * po_valley_fade) * (1.0 - 0.65 * zurich_basin)
    if alpine_region > 0.001:
        ridged = ridged_fbm(warp_x * 0.00052 + 3.1, warp_z * 0.00052 + 7.9, 5)
        spur = ridged_fbm(x * 0.0016, z * 0.0016, 3) * 195.0
        h += alpine_region * (390.0 + ridged * 1360.0 + spur)

    # Signature Alpine massifs up to 2,800 m (Mont Blanc / Matterhorn / Monte Rosa + Eastern Alps)
    h += peak_gauss(x, z, 6800.0, 7800.0, 1450.0, 2800.0 - max(h, 520.0))
    h += peak_gauss(x, z, 8400.0, 5400.0, 1300.0, 2720.0 - max(h, 520.0))
    h += peak_gauss(x, z, 5400.0, 8800.0, 1200.0, 2660.0 - max(h, 520.0))
    h += peak_gauss(x, z, 19500.0, 8800.0, 1800.0, 2680.0 - max(h, 520.0))
    h += peak_gauss(x, z, 23500.0, 14200.0, 1750.0, 2600.0 - max(h, 520.0))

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


def carve_fluvial_valleys_and_erode(grid: list, w: int, h: int) -> None:
    """Apply GeoScape-inspired catchment terrace incision and thermal talus relaxation."""
    river_spine = [
        (6200.0, 7200.0, 2120.0, 320.0),
        (5100.0, 5600.0, 1310.0, 360.0),
        (4120.0, 4120.0, 390.0, 420.0),
        (3200.0, 3400.0, 140.0, 480.0),
        (1200.0, 2380.0, 46.0, 520.0),
        (0.0, 2120.0, 24.0, 540.0),
        (-2900.0, 1780.0, 8.0, 580.0),
    ]
    for iz in range(h):
        wz = MIN_Z + (MAX_Z - MIN_Z) * (iz / (h - 1))
        if wz < 1200.0:
            continue
        for ix in range(w):
            wx = MIN_X + (MAX_X - MIN_X) * (ix / (w - 1))
            best_d2 = 1e18
            best_wy = 0.0
            best_rad = 1.0
            for i in range(len(river_spine) - 1):
                ax, az, ay, ar = river_spine[i]
                bx, bz, by, br = river_spine[i + 1]
                abx, abz = bx - ax, bz - az
                len2 = abx * abx + abz * abz
                t = clamp(((wx - ax) * abx + (wz - az) * abz) / len2, 0.0, 1.0)
                px, pz = ax + abx * t, az + abz * t
                d2 = (wx - px) * (wx - px) + (wz - pz) * (wz - pz)
                if d2 < best_d2:
                    best_d2 = d2
                    best_wy = lerp(ay, by, t)
                    best_rad = lerp(ar, br, t)
            d = math.sqrt(best_d2)
            if d < best_rad:
                w_incise = (1.0 - smoothstep(45.0, best_rad, d)) * 0.42
                v = grid[iz * w + ix]
                if v > best_wy + 18.0:
                    grid[iz * w + ix] = lerp(v, max(best_wy + 8.0, v * 0.86 + best_wy * 0.14), w_incise)

    # Cellular thermal talus erosion (~33 deg scree slope relaxation on rocky slopes)
    def in_tunnel_portal_zone(px: float, pz: float) -> bool:
        return (3750.0 <= px <= 6750.0) and (5850.0 <= pz <= 6550.0)

    cell_step = (MAX_X - MIN_X) / (w - 1)
    talus_thresh = cell_step * 0.65
    for _ in range(8):
        delta = [0.0] * (w * h)
        for iz in range(1, h - 1):
            wz = MIN_Z + (MAX_Z - MIN_Z) * (iz / (h - 1))
            for ix in range(1, w - 1):
                idx = iz * w + ix
                cur = grid[idx]
                if cur < 160.0:
                    continue
                wx = MIN_X + (MAX_X - MIN_X) * (ix / (w - 1))
                if in_tunnel_portal_zone(wx, wz):
                    continue
                offsets = ((idx - 1, -1, 0), (idx + 1, 1, 0), (idx - w, 0, -1), (idx + w, 0, 1))
                max_diff = 0.0
                target_idx = -1
                for ni, ox, oz in offsets:
                    nwx = MIN_X + (MAX_X - MIN_X) * ((ix + ox) / (w - 1))
                    nwz = MIN_Z + (MAX_Z - MIN_Z) * ((iz + oz) / (h - 1))
                    if in_tunnel_portal_zone(nwx, nwz):
                        continue
                    diff = cur - grid[ni]
                    if diff > max_diff:
                        max_diff = diff
                        target_idx = ni
                if max_diff > talus_thresh and target_idx >= 0:
                    transfer = 0.24 * (max_diff - talus_thresh)
                    delta[idx] -= transfer
                    delta[target_idx] += transfer
        for i in range(w * h):
            grid[i] = clamp(grid[i] + delta[i], MIN_ELEV, MAX_ELEV)


def generate_dem(out_path: str) -> None:
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    raw_grid = [0.0] * (WIDTH * HEIGHT)
    idx = 0
    for iz in range(HEIGHT):
        wz = MIN_Z + (MAX_Z - MIN_Z) * (iz / (HEIGHT - 1))
        for ix in range(WIDTH):
            wx = MIN_X + (MAX_X - MIN_X) * (ix / (WIDTH - 1))
            raw_grid[idx] = sample_europe_dem(wx, wz)
            idx += 1

    carve_fluvial_valleys_and_erode(raw_grid, WIDTH, HEIGHT)

    deltas = bytearray(WIDTH * HEIGHT * 2)
    prev_q = 0
    min_h = 1e9
    max_h = -1e9
    elev_range = MAX_ELEV - MIN_ELEV

    for i, h in enumerate(raw_grid):
        min_h = min(min_h, h)
        max_h = max(max_h, h)
        q = int(round(((h - MIN_ELEV) / elev_range) * 65535.0))
        q = max(0, min(65535, q))
        d = (q - prev_q) & 0xFFFF
        struct.pack_into("<H", deltas, i * 2, d)
        prev_q = q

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
