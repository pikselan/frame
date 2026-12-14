"""
Ekspor frame F3-ABS ke STL biner (siap slicer) dari geometri parametrik 2D.

Output: design/F3-ABS_frame.stl  (satu mesh, satuan mm, z=0 = permukaan bed)
"""
from __future__ import annotations

import os
import struct
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)

from geometry import build_frame
from shapely.ops import triangulate, unary_union


def _iter_polys(g):
    if g.is_empty:
        return
    if g.geom_type == "Polygon":
        yield g
    elif g.geom_type in ("MultiPolygon", "GeometryCollection"):
        for x in g.geoms:
            yield from _iter_polys(x)


def _signed_area(coords):
    s = 0.0
    for (xa, ya), (xb, yb) in zip(coords[:-1], coords[1:]):
        s += xa * yb - xb * ya
    return 0.5 * s


def prism_triangles(geom, z0, z1):
    """Prisma solid tertutup dengan winding menghadap keluar (volume positif)."""
    tris = []
    if geom.is_empty:
        return tris
    rings = []
    for poly in _iter_polys(geom):
        ext = list(poly.exterior.coords)
        if _signed_area(ext) < 0:
            ext = ext[::-1]
        rings.append(ext)
        for hole in poly.interiors:
            hc = list(hole.coords)
            if _signed_area(hc) > 0:
                hc = hc[::-1]
            rings.append(hc)
    # tutup atas & bawah
    lines = unary_union([poly.exterior for poly in _iter_polys(geom)] +
                        [r for poly in _iter_polys(geom) for r in poly.interiors])
    inner = geom.buffer(-1e-4)
    for t in triangulate(lines):
        if not inner.contains(t.representative_point()):
            continue
        c = list(t.exterior.coords)[:3]
        if _signed_area(c + [c[0]]) < 0:
            c = c[::-1]
        tris.append([(x, y, z1) for x, y in c])                 # atas, normal +z
        tris.append([(x, y, z0) for x, y in reversed(c)])       # bawah, normal -z
    # sisi vertikal
    for ring in rings:
        for (xa, ya), (xb, yb) in zip(ring[:-1], ring[1:]):
            if abs(xa - xb) < 1e-9 and abs(ya - yb) < 1e-9:
                continue
            tris.append([(xa, ya, z0), (xb, yb, z0), (xb, yb, z1)])
            tris.append([(xa, ya, z0), (xb, yb, z1), (xa, ya, z1)])
    return tris


def profile_prism_triangles(profile_xz, y0, y1):
    """Profil di bidang XZ (x horizontal, z vertikal) diekstrusi sepanjang y (y0..y1).
    Triangulasi memakai prism_triangles pada bidang (x, z_lokal = y), lalu tukar sumbu y<->z
    (permutasi ganjil) dan balik urutan verteks agar normal tetap menghadap keluar."""
    tris = prism_triangles(profile_xz, y0, y1)  # koordinat: (x, z_profil, y_ekstrusi)
    out = []
    for a, b, c in tris:
        out.append([(a[0], a[2], a[1]), (c[0], c[2], c[1]), (b[0], b[2], b[1])])
    return out


def build_triangles(fr):
    p = fr["params"]
    tris = []
    tris += prism_triangles(fr["lower_plate"], 0.0, fr["t_pocket"])
    tris += prism_triangles(fr["upper_plate"], fr["t_pocket"], p["base_t"])
    tris += prism_triangles(fr["boss_solid"], p["base_t"], p["center_t"])
    for r in fr["rib_solids"]:
        tris += prism_triangles(r, p["base_t"], fr["rib_top"])
    # post kamera: kurangi lubang engsel (tembus arah y sepanjang tebal post)
    piv = unary_union(fr["pivot_holes"])
    for po in fr["posts"]:
        tris += prism_triangles(po.difference(piv), 0.0, p["cam_post_h"])
    w = fr["backstop"]["width"] / 2.0
    tris += profile_prism_triangles(fr["backstop"]["profile_xz"], -w, w)
    return tris


def volume_of(tris):
    vol = 0.0
    for a, b, c in tris:
        vol += (a[0] * (b[1] * c[2] - b[2] * c[1])
                - a[1] * (b[0] * c[2] - b[2] * c[0])
                + a[2] * (b[0] * c[1] - b[1] * c[0])) / 6.0
    return vol


def write_stl(path, tris, header="F3-ABS frame 3 inch (mm)"):
    with open(path, "wb") as f:
        f.write(header.encode()[:80].ljust(80, b" "))
        f.write(struct.pack("<I", len(tris)))
        for a, b, c in tris:
            (ax, ay, az), (bx, by, bz), (cx, cy, cz) = a, b, c
            ux, uy, uz = bx - ax, by - ay, bz - az
            vx, vy, vz = cx - ax, cy - ay, cz - az
            nx, ny, nz = uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx
            ln = (nx * nx + ny * ny + nz * nz) ** 0.5 or 1.0
            f.write(struct.pack("<12fH", nx / ln, ny / ln, nz / ln,
                                ax, ay, az, bx, by, bz, cx, cy, cz, 0))


def main():
    fr = build_frame()
    tris = build_triangles(fr)
    out_dir = os.path.join(ROOT, "design")
    os.makedirs(out_dir, exist_ok=True)
    out = os.path.join(out_dir, "F3-ABS_frame.stl")
    write_stl(out, tris)
    vol = volume_of(tris)
    print(f"STL ditulis: {out}  ({len(tris)} segitiga, {os.path.getsize(out)/1024:.0f} KB)")
    print(f"Volume mesh = {vol:.0f} mm^3 (geometri 2D: {fr['volume_total']:.0f} mm^3)")
    print(f"Massa ABS 100% infill = {vol*1.04e-3:.2f} g (geometri: {fr['mass_total']:.2f} g)")


if __name__ == "__main__":
    main()
