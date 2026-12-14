#!/usr/bin/env python3
"""F3-V2 — ekspor STL (satuan mm, z = 0 = permukaan bed cetak).

  design/F3-V2_bottom.stl : pelat bawah + post kamera + guard sisi + backstop
  design/F3-V2_top.stl    : pelat atas (dipetak terpisah, menghadap bed)
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from export_stl import prism_triangles, profile_prism_triangles, volume_of, write_stl
from geometry_v2 import build_frame_v2

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(ROOT, "design")


def build_triangles(fr):
    p = fr["params"]
    tris = []
    # pelat bawah (0 -> base_t)
    tris += prism_triangles(fr["bottom_plate"], 0.0, p["base_t"])
    # post kamera (0 -> post_h; menembus pelat, union di slicer)
    for post in fr["posts"]:
        tris += prism_triangles(post, 0.0, p["cam_post_h"])
    # guard sisi (base_t -> base_t + wall_h)
    for w in fr["walls"]:
        tris += prism_triangles(w, p["base_t"], p["base_t"] + p["wall_h"])
    # backstop (berdiri di atas pelat)
    bs = fr["backstop"]
    tris += profile_prism_triangles(bs["profile_xz"],
                                    -bs["width"] / 2.0, bs["width"] / 2.0)
    return tris


def main():
    fr = build_frame_v2()
    p = fr["params"]

    bottom = build_triangles(fr)
    path_b = os.path.join(OUT, "F3-V2_bottom.stl")
    write_stl(path_b, bottom, header="F3-V2 bottom plate frame 3 inch (mm)")
    vb = volume_of(bottom)

    top = prism_triangles(fr["top_plate"], 0.0, p["top_t"])
    path_t = os.path.join(OUT, "F3-V2_top.stl")
    write_stl(path_t, top, header="F3-V2 top plate frame 3 inch (mm)")
    vt = volume_of(top)

    m = (vb + vt) * 1.04e-3
    print(f"Bottom: {len(bottom)} segitiga, {os.path.getsize(path_b)//1024} KB, "
          f"volume {vb:.0f} mm3")
    print(f"Top   : {len(top)} segitiga, {os.path.getsize(path_t)//1024} KB, "
          f"volume {vt:.0f} mm3")
    print(f"Volume mesh total {vb+vt:.0f} mm3 (geometri {fr['volume']['total']:.0f}) "
          f"-> massa {m:.2f} g (geometri {fr['mass_total']:.2f} g)")


if __name__ == "__main__":
    main()
