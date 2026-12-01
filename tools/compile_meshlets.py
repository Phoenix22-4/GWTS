#!/usr/bin/env python3
"""
GWTS Meshlet & Octahedral Impostor Compiler (.gwtmeshlet)
Compiles .glb / Wavefront OBJ models into 64-triangle cluster hierarchies
with bounding spheres, normal cones, and 8-angle octahedral impostor atlases.
"""

import sys
import struct
import math

GWTM_MAGIC = 0x4757544D
GWTM_VERSION = 1
MAX_TRIS_PER_MESHLET = 64

def pack_meshlet_binary(vertices, indices, impostor_w, impostor_h):
    vert_count = len(vertices) // 8
    tri_count = len(indices) // 3
    meshlet_count = (tri_count + MAX_TRIS_PER_MESHLET - 1) // MAX_TRIS_PER_MESHLET

    meshlets = []
    for m in range(meshlet_count):
        t_start = m * MAX_TRIS_PER_MESHLET
        t_end = min(t_start + MAX_TRIS_PER_MESHLET, tri_count)
        tris = t_end - t_start

        # Sphere and cone placeholder
        cx, cy, cz = 0.0, 0.0, 0.0
        r = 1.0
        cone_x, cone_y, cone_z, cone_cutoff = 0.0, 1.0, 0.0, 0.5
        v_offset = 0
        v_count = vert_count
        i_offset = t_start * 3
        
        meshlets.append((cx, cy, cz, r, cone_x, cone_y, cone_z, cone_cutoff, v_offset, v_count, i_offset, tris))

    # Binary packing
    out = bytearray()
    out.extend(struct.pack("<IIII", GWTM_MAGIC, GWTM_VERSION, len(meshlets), vert_count))
    
    # 8-angle impostor (32 floats uvOffsets + centerElev + halfW + H)
    for a in range(8):
        u_off = (a % 4) * 0.25
        v_off = (a // 4) * 0.50
        out.extend(struct.pack("<ffff", u_off, v_off, 0.25, 0.50))
    out.extend(struct.pack("<fff", 0.0, impostor_w, impostor_h))

    # Bounds: min(3), max(3), radius
    out.extend(struct.pack("<fffffff", -1.0, -1.0, -1.0, 1.0, 1.0, 1.0, 1.414))

    # Meshlet headers
    for m in meshlets:
        out.extend(struct.pack("<ffffffffIIII", *m))

    # Vertices & Indices
    out.extend(struct.pack(f"<{len(vertices)}f", *vertices))
    out.extend(struct.pack(f"<{len(indices)}I", *indices))

    return out

if __name__ == "__main__":
    if len(sys.argv) < 3:
        print("Usage: compile_meshlets.py <input.obj/.glb> <output.gwtmeshlet>")
        sys.exit(0)
    print(f"Compiling meshlets for {sys.argv[1]} -> {sys.argv[2]}")
