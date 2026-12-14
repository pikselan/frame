"""
Render gambar teknik (JPG) F3-ABS dari geometri parametrik.

Output (folder design/):
  01_iso_atas.jpg        — tampilan isometrik atas (3D solid)
  02_iso_bawah.jpg       — tampilan isometrik bawah
  03_top_dimensions.jpg  — gambar teknik top view + dimensi utama
  04_cross_sections.jpg  — penampang lengan (A-A) & badan tengah (B-B)
  05_bottom_dimensions.jpg — tampilan bawah + dimensi lubang/slot
  06_exploded_layout.jpg — layout komponen & validasi prop 3"
  07_simulation.jpg      — grafik simulasi massa/tegangan/defleksi/frekuensi
  08_front_side.jpg      — tampak depan & samping (tinggi, kamera 20°, sudut lengan)
"""
from __future__ import annotations

import json
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Polygon as MplPolygon, Circle, FancyBboxPatch, Rectangle, Arc, Wedge
from mpl_toolkits.mplot3d.art3d import Poly3DCollection, Line3DCollection
from shapely.geometry import Polygon, MultiPolygon, Point, box, LineString
from shapely.ops import unary_union, triangulate

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
from geometry import (default_params, build_frame, backstop_geometry, rounded_square,
                      section_properties, arm_halfwidth, ARM_ANGLES, arm_frame,
                      motor_positions, RHO_ABS)

OUT = os.path.join(ROOT, "design")
os.makedirs(OUT, exist_ok=True)

# palet warna
C_BASE = "#2f3640"
C_POCKET = "#4b5563"
C_RIB = "#ff9f1c"
C_CENTER = "#1f2933"
C_POST = "#3d5a80"
C_BACK = "#2b6cb0"
C_ACCENT = "#e63946"
C_DIM = "#1d3557"
C_GRID = "#d9dee3"
C_PAPER = "#ffffff"
C_PROP = "#e07a5f"
C_MOTOR = "#495057"
C_CAM = "#3d405b"
C_BATT = "#8ac926"

plt.rcParams.update({
    "font.family": "DejaVu Sans",
    "font.size": 10,
    "axes.titlesize": 13,
    "axes.titleweight": "bold",
    "savefig.facecolor": C_PAPER,
    "figure.facecolor": C_PAPER,
})


# ======================================================================================
# Utilitas bentuk
# ======================================================================================
def iter_polys(geom):
    if geom.is_empty:
        return
    if isinstance(geom, Polygon):
        yield geom
    elif isinstance(geom, MultiPolygon):
        for g in geom.geoms:
            yield from iter_polys(g)
    elif hasattr(geom, "geoms"):
        for g in geom.geoms:
            yield from iter_polys(g)


def geom_to_path(geom):
    """Shapely polygon/multipolygon -> matplotlib Path (dengan lubang)."""
    from matplotlib.path import Path
    verts, codes = [], []
    for poly in iter_polys(geom):
        for ring in [poly.exterior] + list(poly.interiors):
            coords = list(ring.coords)
            verts.extend(coords)
            codes.extend([Path.MOVETO] + [Path.LINETO] * (len(coords) - 2) + [Path.CLOSEPOLY])
    if not verts:
        return None
    return Path(verts, codes)


def fill_geom(ax, geom, **kw):
    from matplotlib.patches import PathPatch
    pth = geom_to_path(geom)
    if pth is None:
        return None
    patch = PathPatch(pth, **kw)
    ax.add_patch(patch)
    return patch


def draw_geom_2d(ax, geom, facecolor, edgecolor="none", lw=0.6, alpha=1.0,
                 zorder=2, hatch=None, ls=None):
    kw = dict(facecolor=facecolor, edgecolor=edgecolor, lw=lw,
              alpha=alpha, zorder=zorder, hatch=hatch)
    if ls is not None:
        kw["ls"] = ls
    for poly in iter_polys(geom):
        fill_geom(ax, poly, **kw)


def dim_arrow(ax, p1, p2, text, offset=0.0, color=C_DIM, fontsize=9, ha="center",
              va="center", text_offset=(0, 0), lw=1.0, rotation=None, arrowstyle="<|-|>",
              shrinkA=0, shrinkB=0, zorder=20, bbox=True):
    """Garis dimensi dengan panah ganda + teks."""
    from matplotlib.patches import FancyArrowPatch
    ax.annotate("", xy=p2, xytext=p1,
                arrowprops=dict(arrowstyle=arrowstyle, color=color, lw=lw,
                                shrinkA=shrinkA, shrinkB=shrinkB), zorder=zorder)
    mx = (p1[0] + p2[0]) / 2 + text_offset[0]
    my = (p1[1] + p2[1]) / 2 + text_offset[1]
    kw = dict(color=color, fontsize=fontsize, ha=ha, va=va, zorder=zorder + 1)
    if bbox:
        kw["bbox"] = dict(boxstyle="round,pad=0.18", fc="white", ec="none", alpha=0.85)
    if rotation is not None:
        kw["rotation"] = rotation
    ax.text(mx, my, text, **kw)


def leader(ax, xy, xytext, text, color=C_DIM, fontsize=8.5, ha="left", va="center", zorder=22):
    ax.annotate(text, xy=xy, xytext=xytext, fontsize=fontsize, color=color,
                ha=ha, va=va, zorder=zorder,
                arrowprops=dict(arrowstyle="-", color=color, lw=0.8,
                                shrinkA=0, shrinkB=2),
                bbox=dict(boxstyle="round,pad=0.18", fc="white", ec="none", alpha=0.8))


# ======================================================================================
# 3D solid dari layer 2D
# ======================================================================================
def layer_triangles(geom, z):
    """Triangulasi permukaan atas/bawah poligon dengan lubang."""
    tris = []
    boundary = []
    for poly in iter_polys(geom):
        boundary.append(poly.exterior)
        boundary.extend(poly.interiors)
    if not boundary:
        return tris, []
    lines = unary_union(boundary)
    tri_geoms = triangulate(lines)
    inner = geom.buffer(-1e-4)
    for t in tri_geoms:
        if inner.contains(t.representative_point()):
            tris.append([(x, y, z) for x, y in list(t.exterior.coords)[:3]])
    return tris, [list(r.coords) for r in boundary]


def _hex_rgb(h):
    h = h.lstrip("#")
    return np.array([int(h[i:i + 2], 16) for i in (0, 2, 4)], dtype=float) / 255.0


LIGHT_DIR = np.array([-0.45, -0.55, 0.70])
LIGHT_DIR = LIGHT_DIR / np.linalg.norm(LIGHT_DIR)


def _shaded_colors(faces, color):
    base = _hex_rgb(color)
    cols = []
    for f in faces:
        a = np.array(f[0], dtype=float)
        b = np.array(f[1], dtype=float)
        c = np.array(f[2], dtype=float)
        n = np.cross(b - a, c - a)
        ln = np.linalg.norm(n)
        if ln < 1e-12:
            cols.append(tuple(base * 0.8) + (1.0,))
            continue
        n = n / ln
        # pastikan menghadap "ke luar" (ke arah pengamat umumnya +z)
        if n[2] < 0 and abs(n[2]) > 0.2:
            n = -n
        d = 0.58 + 0.42 * max(0.0, float(np.dot(n, LIGHT_DIR)))
        cols.append(tuple(np.clip(base * d, 0, 1)) + (1.0,))
    return cols


def faces_collection(faces, color, alpha=1.0, edge="#00000018", lw=0.08):
    cols = _shaded_colors(faces, color)
    cols = [(r, g, b, alpha) for (r, g, b, _) in cols]
    return Poly3DCollection(faces, facecolors=cols, edgecolors=edge, linewidths=lw)



def prism_faces(geom, z0, z1):
    faces = []
    tris_top, rings = layer_triangles(geom, z1)
    faces.extend(tris_top)
    for ring in rings:
        for (xa, ya), (xb, yb) in zip(ring[:-1], ring[1:]):
            if abs(xa - xb) < 1e-9 and abs(ya - yb) < 1e-9:
                continue
            faces.append([(xa, ya, z0), (xb, yb, z0), (xb, yb, z1), (xa, ya, z1)])
    return faces


def make_collection(faces, colors, alpha=1.0, edge="#00000018", lw=0.06):
    """Satu Poly3DCollection untuk semua wajah agar pengurutan kedalaman benar."""
    fcols = []
    for f, color in zip(faces, colors):
        base = _hex_rgb(color)
        a = np.array(f[0], dtype=float); b = np.array(f[1], dtype=float); c = np.array(f[2], dtype=float)
        n = np.cross(b - a, c - a)
        ln = np.linalg.norm(n)
        if ln < 1e-12:
            d = 0.8
        else:
            n = n / ln
            d = 0.55 + 0.45 * abs(float(np.dot(n, LIGHT_DIR)))
        fcols.append(tuple(np.clip(base * d, 0, 1)) + (alpha,))
    return Poly3DCollection(faces, facecolors=fcols, edgecolors=edge, linewidths=lw)

def poly_to_collection(geom, z0, z1, color, alpha=1.0, edge="#00000018", lw=0.08):
    """Prisma hasil ekstrusi 2D polygon z0..z1 dengan shading sederhana."""
    faces = []
    tris_top, rings = layer_triangles(geom, z1)
    faces.extend(tris_top)
    for ring in rings:
        for (xa, ya), (xb, yb) in zip(ring[:-1], ring[1:]):
            if abs(xa - xb) < 1e-9 and abs(ya - yb) < 1e-9:
                continue
            faces.append([(xa, ya, z0), (xb, yb, z0), (xb, yb, z1), (xa, ya, z1)])
    # urutkan face sisi agar normal mengarah keluar: cek tanpa perlu (shading toleran)
    return faces_collection(faces, color, alpha, edge, lw)


def box_boxes(x0, x1, y0, y1, z0, z1):
    v = [(x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0),
         (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)]
    idx = [(0, 1, 2, 3), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)]
    return [[v[i] for i in f] for f in idx]


def box_faces(x0, x1, y0, y1, z0, z1):
    return box_boxes(x0, x1, y0, y1, z0, z1)


def cylinder_faces(cx, cy, r, z0, z1, n=28):
    faces = []
    top = [(cx + r * math.cos(2 * math.pi * i / n), cy + r * math.sin(2 * math.pi * i / n), z1)
           for i in range(n)]
    bot = [(cx + r * math.cos(2 * math.pi * i / n), cy + r * math.sin(2 * math.pi * i / n), z0)
           for i in range(n)]
    faces.append(top[::-1])
    faces.append(bot)
    for i in range(n):
        j = (i + 1) % n
        faces.append([bot[i], bot[j], top[j], top[i]])
    return faces


def add_frame_3d(ax, fr, alpha=1.0, show_pocket=True, edge=True):
    p = fr["params"]
    ec = "#0000002a" if edge else "none"
    faces, colors = [], []

    def add(geom, z0, z1, color):
        fs = prism_faces(geom, z0, z1)
        faces.extend(fs)
        colors.extend([color] * len(fs))

    # pelat bawah + atas (dengan kantong)
    add(fr["lower_plate"], 0.0, fr["t_pocket"], "#3b4654")
    add(fr["upper_plate"], fr["t_pocket"], p["base_t"], "#566476" if show_pocket else "#3b4654")
    # blok tengah (badan atas)
    add(fr["center_upper"], p["base_t"], p["center_t"], "#26303c")
    # rusuk T-beam
    for r in fr["rib_solids"]:
        add(r, p["base_t"], fr["rib_top"], "#f2994a")
    # post kamera
    for po in fr["posts"]:
        add(po, 0.0, p["cam_post_h"], "#3d5a80")
    # backstop + gusset (profil XZ diekstrusi ke arah y)
    prof = fr["backstop"]["profile_xz"]
    w = fr["backstop"]["width"] / 2.0
    bfaces = []
    for poly in iter_polys(prof):
        coords = list(poly.exterior.coords)
        for yy in (-w, w):
            bfaces.append([(x, yy, z) for x, z in coords])
        for (xa, za), (xb, zb) in zip(coords[:-1], coords[1:]):
            bfaces.append([(xa, -w, za), (xb, -w, zb), (xb, w, zb), (xa, w, za)])
    faces.extend(bfaces)
    colors.extend(["#4f83cc"] * len(bfaces))

    ax.add_collection3d(make_collection(faces, colors, alpha, ec, 0.06))


def setup_3d(ax, fr, elev=38, azim=-55, zoom=1.0):
    p = fr["params"]
    R = 63
    ax.set_xlim(-R, R)
    ax.set_ylim(-R, R)
    ax.set_zlim(-2, 46)
    ax.set_box_aspect((2 * R, 2 * R, 48), zoom=zoom)
    ax.view_init(elev=elev, azim=azim)
    ax.set_axis_off()


def add_props_3d(ax, fr, alpha=0.30):
    p = fr["params"]
    motors = fr["motors"]
    z_prop = p["base_t"] + 13.0
    faces, colors = [], []
    for (mx, my) in motors:
        fs = cylinder_faces(mx, my, 7.5, p["base_t"], p["base_t"] + 8.0, 20)
        faces.extend(fs); colors.extend(["#7a828a"] * len(fs))
    for idx, (mx, my) in enumerate(motors):
        ang = math.radians(ARM_ANGLES[idx] + 25)
        r = p["prop_dia"] / 2.0
        ts = np.linspace(0, 2 * np.pi, 40)
        u = r * np.cos(ts); v = 0.32 * r * np.sin(ts)
        xs = mx + u * math.cos(ang) - v * math.sin(ang)
        ys = my + u * math.sin(ang) + v * math.cos(ang)
        poly = [(x, y, z_prop) for x, y in zip(xs, ys)]
        faces.append(poly); colors.append("#ef8354")
    ax.add_collection3d(make_collection(faces, colors, alpha, "none", 0))


def add_camera_3d(ax, fr, alpha=0.9):
    p = fr["params"]
    th = math.radians(p["cam_tilt_deg"])
    ct, st = math.cos(th), math.sin(th)
    xp, zp, h = p["cam_pivot_x"], p["cam_pivot_z"], p["cam_half"]

    def rot(u, v, w_):
        return (xp + u * ct - w_ * st, v, zp + u * st + w_ * ct)

    v = [rot(-h, -h, -h), rot(h, -h, -h), rot(h, h, -h), rot(-h, h, -h),
         rot(-h, -h, h), rot(h, -h, h), rot(h, h, h), rot(-h, h, h)]
    idx = [(0, 1, 2, 3), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)]
    faces = [[v[i] for i in f] for f in idx]
    colors = ["#5c5c85"] * len(faces)
    x_lens = xp + (h + p["lens_protrusion"]) * ct
    z_lens = zp + (h + p["lens_protrusion"]) * st
    ts = np.linspace(0, 2 * np.pi, 20)
    ring = [(xp + h * ct + p["lens_r"] * math.cos(t) * ct, p["lens_r"] * math.sin(t),
             zp + h * st + p["lens_r"] * math.cos(t) * st) for t in ts]
    ring2 = [(x_lens + p["lens_r"] * math.cos(t) * ct, p["lens_r"] * math.sin(t),
              z_lens + p["lens_r"] * math.cos(t) * st) for t in ts]
    f2 = [ring, ring2[::-1]] + [[ring[i], ring[(i + 1) % 20], ring2[(i + 1) % 20], ring2[i]]
                                for i in range(20)]
    faces.extend(f2); colors.extend(["#22222a"] * len(f2))
    ax.add_collection3d(make_collection(faces, colors, alpha, "#00000030", 0.1))


def add_battery_3d(ax, fr, alpha=0.55):
    p = fr["params"]
    mat = p["base_t"] + 12.0  # perkiraan
    # baterai 3S/4S 450-650 mAh ~ 55 x 18 x 18 mm
    ax.add_collection3d(make_collection(box_faces(-36, 19, -9.5, 9.5, p["center_t"] + 0.2, p["center_t"] + 17.5),
                                         ["#8ac926"] * 6, alpha, "#00000030", 0.15))


# ======================================================================================
# Gambar 1 & 2: isometrik
# ======================================================================================
def render_iso(fr, filename, elev, azim, title, subtitle, show_extras=False, zoom=1.0, aspect_note=None):
    fig = plt.figure(figsize=(12, 8.2), dpi=160)
    ax = fig.add_axes([0.06, 0.13, 0.88, 0.76], projection="3d")
    ax.set_facecolor("none")
    add_frame_3d(ax, fr)
    if show_extras:
        add_props_3d(ax, fr)
        add_camera_3d(ax, fr)
        add_battery_3d(ax, fr)
    setup_3d(ax, fr, elev=elev, azim=azim, zoom=zoom)
    fig.text(0.5, 0.955, title, ha="center", va="top", fontsize=17, fontweight="bold", color="#111827")
    fig.text(0.5, 0.92, subtitle, ha="center", va="top", fontsize=10, color="#4b5563")
    # legenda pojok
    lines = [
        ("Pelat lengan + pad (t = %.1f mm, kantong 1.4 mm)" % fr["params"]["base_t"], "#566476"),
        ("Rusuk T-beam (b = %.1f, h = %.1f mm)" % (fr["params"]["rib_b"], fr["params"]["rib_h"]), C_RIB),
        ("Pelat tengah 44×44×4.0 + cincin boss FC", C_CENTER),
        ("Post kamera + backstop 20°", C_BACK),
    ]
    if show_extras:
        lines += [("Motor 1404/1504 + prop 3\" (referensi)", C_PROP), ("Kamera 19x19 + baterai 3S/4S (referensi)", C_BATT)]
    y = 0.035 + 0.021 * len(lines)
    for txt, col in lines:
        fig.patches.append(Rectangle((0.035, y - 0.008), 0.012, 0.014, transform=fig.transFigure,
                                     facecolor=col, edgecolor="none"))
        fig.text(0.055, y, txt, fontsize=8.5, va="center", color="#374151")
        y -= 0.021
    if aspect_note:
        fig.text(0.975, 0.03, aspect_note, ha="right", va="bottom", fontsize=8, color="#6b7280")
    out = os.path.join(OUT, filename)
    fig.savefig(out, dpi=160)
    plt.close(fig)
    print("saved", out)


# ======================================================================================
# Gambar 3: top view dengan dimensi
# ======================================================================================
def render_top_dimensions(fr):
    p = fr["params"]
    fig, ax = plt.subplots(figsize=(16, 13.4), dpi=160)
    ax.set_aspect("equal")
    lim = 132
    y_top, y_bot = 112, -126
    ax.set_xlim(-lim, lim)
    ax.set_ylim(y_bot, y_top)

    # grid mm
    for g in range(-120, 121, 10):
        ax.plot([g, g], [y_bot, y_top], color=C_GRID, lw=0.5, zorder=0)
        ax.plot([-lim, lim], [g, g], color=C_GRID, lw=0.5, zorder=0)

    # cakram sapuan prop 3" (garis putus)
    for (mx, my) in fr["motors"]:
        ax.add_patch(Circle((mx, my), p["prop_dia"] / 2, fill=False, ec=C_PROP, lw=1.0, ls=(0, (5, 3)), zorder=1))
        ax.add_patch(Circle((mx, my), 0.8, color=C_PROP, zorder=4))

    # layer: pelat bawah (penuh) lalu atas (dengan kantong)
    draw_geom_2d(ax, fr["base_solid"], C_BASE, edgecolor="#111827", lw=0.8, zorder=2)
    draw_geom_2d(ax, fr["pocket_union"], C_POCKET, edgecolor="#94a3b8", lw=0.5, zorder=3)
    # lubang FC (tampak tembus) — gambar ulang putih karena center_upper dilubangi
    holes = unary_union(fr["motor_holes"] + fr["fc_holes"] + fr["strap_slots"] + fr["zip_slots"] + fr["ant_slots"])
    draw_geom_2d(ax, holes, "white", edgecolor="#111827", lw=0.5, zorder=4)
    # cincin boss FC (di atas pelat tengah)
    draw_geom_2d(ax, fr["boss_solid"], "#475569", edgecolor="#0f172a", lw=0.5, zorder=3.5)
    # rusuk di atas
    for r in fr["rib_solids"]:
        draw_geom_2d(ax, r, C_RIB, edgecolor="#9a5b00", lw=0.7, zorder=5)
    for po in fr["posts"]:
        draw_geom_2d(ax, po, C_POST, edgecolor="#0f172a", lw=0.6, zorder=6)
        fill_geom(ax, Point(p["cam_pivot_x"], (p["cam_gap"] / 2 + p["cam_post_t"] / 2) * np.sign(po.bounds[1] + po.bounds[3])).buffer(p["cam_hole_d"] / 2),
                  facecolor="white", edgecolor="#111827", lw=0.5, zorder=7)
    # backstop (garis proyeksi di lantai, putus-putus)
    bx0, by0, bx1, by1 = fr["backstop"]["profile_xz"].bounds
    ax.add_patch(Rectangle((bx0, -p["backstop_w"] / 2), bx1 - bx0, p["backstop_w"],
                           fill=False, ec=C_BACK, lw=1.2, ls=(0, (3, 2)), zorder=8))
    # kamera 19x19 proyeksi
    th = math.radians(p["cam_tilt_deg"])
    hc = p["cam_half"]
    xp, zp = p["cam_pivot_x"], p["cam_pivot_z"]
    corners = []
    for u in (-hc, hc):
        for w_ in (-hc, hc):
            corners.append((xp + u * math.cos(th) - w_ * math.sin(th), 0))
    xc_min = min(c[0] for c in corners)
    xc_max = max(c[0] for c in corners)
    ax.add_patch(Rectangle((xc_min, -hc), xc_max - xc_min, 2 * hc, fill=False, ec=C_ACCENT,
                           lw=1.4, ls=(0, (4, 2)), zorder=9))

    # ---- dimensi ----
    # wheelbase diagonal (motor 315° ke 135°) — label digeser ke kuadran kiri-bawah agar tidak menutup pusat
    m = fr["motors"]
    dim_arrow(ax, m[3], m[1], f"WHEELBASE {p['wheelbase']:.0f} mm (diagonal, True-X)",
              color=C_DIM, fontsize=10, text_offset=(-52, -34), rotation=45, lw=1.2)
    # lebar total / panjang total
    b = fr["bbox"]
    dim_arrow(ax, (b[0], -105), (b[2], -105), f"LEBAR {b[2]-b[0]:.1f} mm", text_offset=(0, -6), fontsize=10, lw=1.1)
    dim_arrow(ax, (108, b[1]), (108, b[3]), f"PANJANG {b[3]-b[1]:.1f} mm", text_offset=(20, 0),
              fontsize=10, ha="center", lw=1.1)
    # blade span
    dim_arrow(ax, (m[0][0] - p["prop_dia"] / 2, 100), (m[0][0] + p["prop_dia"] / 2, 100),
              "SPAN PROP 3\" = 76.2 mm", color=C_PROP, fontsize=9, text_offset=(0, 6), lw=0.9)
    # jarak pusat ke pusat motor bersebelahan
    dim_arrow(ax, m[0], m[0] + (-m[0][0] + m[0][0] - 0, 0), "", color="#6b7280") if False else None
    dim_arrow(ax, (m[0][0], m[0][1]), (m[0][0], -m[0][1]), "106.1 pusat–pusat", color="#6b7280", fontsize=8.5,
              text_offset=(10, 0), lw=0.8, rotation=90)
    # sudut lengan
    ax.plot([0, 92 * math.cos(math.radians(45))], [0, 92 * math.sin(math.radians(45))],
            color=C_DIM, lw=0.7, ls="-.", zorder=1)
    ax.add_patch(Arc((0, 0), 44, 44, theta1=0, theta2=45, color=C_DIM, lw=1.0, zorder=15))
    ax.text(24, 11, "45.0°", fontsize=9, color=C_DIM, rotation=22, ha="center", va="center", zorder=16,
            bbox=dict(boxstyle="round,pad=0.15", fc="white", ec="none", alpha=0.8))

    # centerline
    ax.plot([-lim, lim], [0, 0], color="#94a3b8", lw=0.6, ls=(0, (8, 4, 2, 4)), zorder=1)
    ax.plot([0, 0], [-lim, lim], color="#94a3b8", lw=0.6, ls=(0, (8, 4, 2, 4)), zorder=1)

    # callout
    leader(ax, (10.5, 10.5), (-118, 60), "Pelat tengah 44×44 (t = 2.8) + cincin boss FC 31×31 (t = 4.0)\nlubang FC 20×20 & 25.5×25.5 (M2) menembus cincin", fontsize=8.5, ha="left")
    leader(ax, (-15, 24), (-118, 34), "Kantong pengurang massa,\nkedalaman 1.4 mm (sisa 1.4 mm)", fontsize=8.5, ha="left")
    leader(ax, (44 * math.cos(math.radians(135)) * -1, 44 * math.sin(math.radians(135))),
           (-118, 90), "Rusuk T-beam 3.6 × 6.0 mm\n(di atas pelat, menyatu ke pelat tengah)", fontsize=8.5, ha="left")
    leader(ax, m[1], (-118, 108), "Pad motor Ø18.4 mm, pola 9×9 M2\n(4 lubang Ø2.4)", fontsize=8.5, ha="left")
    leader(ax, (-p["strap_x_len"] / 2, -p["strap_y"]), (20, 78), "Slot strap baterai 22 × 2.6 mm\n(2 buah, Y = ±17.5)", fontsize=8.5, ha="left")
    leader(ax, (p["cam_post_x1"] - 1, 11.5), (74, 46), "Post kamera: celah 19 mm,\nengsel M2 di X=29, Z=17", fontsize=8.5, ha="left")
    leader(ax, (xc_min - 5, -4), (66, -62), "Kamera micro 19×19, tilt 20°\n(proyeksi tapak kamera)", color=C_ACCENT, fontsize=8.5, ha="left")
    leader(ax, (p["zip_s"][0] * math.cos(math.radians(45)), -p["zip_s"][0] * math.sin(math.radians(45))),
           (14, -108), "2 slot zip-tie 4.5 × 1.8 mm per lengan\n(kabel motor + pengikat)", fontsize=8.5, ha="left")
    leader(ax, (p["ant_x"][0] + 2, -5), (-118, -72), "2 slot antena 4 × 1.8 mm\n(X = -20…-16)", fontsize=8.5, ha="left")

    # judul
    fig.text(0.5, 0.975, "F3-ABS — TAMPA ATAS (TOP VIEW) DENGAN DIMENSI UTAMA", ha="center", va="top",
             fontsize=16, fontweight="bold", color="#111827")
    fig.text(0.5, 0.948, "Semua ukuran dalam mm · skala gambar 1:1 pada cetak A3 (sesuaikan saat mencetak) · "
                         "garis putus oranye = sapuan baling-baling 3 inci", ha="center", va="top",
             fontsize=9.5, color="#4b5563")

    # blok judul teknik
    info = ("F3-ABS MINIMALIST 3\"\n"
            "Material : ABS (FDM)\n"
            f"Massa    : {fr['mass_total']:.1f} g @100% infill\n"
            f"Ukuran   : {fr['bbox'][2]-fr['bbox'][0]:.1f} × {fr['bbox'][3]-fr['bbox'][1]:.1f} mm\n"
            f"Tinggi   : {max(fr['params']['cam_post_h'], fr['backstop']['z_top']):.1f} mm (kamera)\n"
            "Wheelbase: 150 mm True-X\n"
            "Prop     : 3 inci (76.2 mm)\n"
            "Motor    : 1404/1504, 9×9 M2\n"
            "FC       : 20×20 / 25.5×25.5 M2\n"
            "Kamera   : micro 19×19, tilt 20°\n"
            "Satuan   : mm")
    fig.text(0.012, 0.022, info, fontsize=8.2, family="DejaVu Sans", va="bottom", ha="left",
             bbox=dict(boxstyle="round,pad=0.5", fc="#f8fafc", ec="#cbd5e1", lw=0.8))
    out = os.path.join(OUT, "03_top_dimensions.jpg")
    fig.savefig(out, dpi=160, bbox_inches="tight", pad_inches=0.15)
    plt.close(fig)
    print("saved", out)


# ======================================================================================
# Gambar 4: penampang
# ======================================================================================
def render_sections(fr, res):
    p = fr["params"]
    fig = plt.figure(figsize=(15.5, 10.0), dpi=160)
    gs = fig.add_gridspec(2, 2, height_ratios=[1.35, 1.0], width_ratios=[1.35, 1.0],
                          left=0.04, right=0.98, top=0.885, bottom=0.05, hspace=0.34, wspace=0.16)

    base_t = p["base_t"]; t_pock = fr["t_pocket"]
    cs2 = p["center_size"] / 2.0
    s_pad_end = fr["motor_r"] + p["pad_r"]
    rib_top = fr["rib_top"]

    # ---------- (a) A-A: potongan memanjang sepanjang sumbu lengan 45° ----------
    ax = fig.add_subplot(gs[0, :])
    ax.set_aspect("equal")

    def layer_intervals(geom):
        """Interval s pada garis sumbu lengan (v=0, 45°) yang berada di dalam geom."""
        pts = [(s_ * math.cos(math.radians(45)), s_ * math.sin(math.radians(45)))
               for s_ in np.linspace(-40, 90, 2600)]
        line = LineString(pts)
        inter = geom.intersection(line)
        out = []
        if inter.is_empty:
            return out
        geoms = inter.geoms if hasattr(inter, "geoms") else [inter]
        for g in geoms:
            if g.geom_type == "LineString" and g.length > 0.3:
                c = list(g.coords)
                sa = (c[0][0] + c[0][1]) / math.sqrt(2)
                sb = (c[-1][0] + c[-1][1]) / math.sqrt(2)
                out.append((min(sa, sb), max(sa, sb)))
        return sorted(out)

    def draw_intervals(intervals, z0, z1, fc, ec="#111827", lw=0.8, z=3, hatch=None):
        for a, b in intervals:
            ax.add_patch(Rectangle((a, z0), b - a, z1 - z0, fc=fc, ec=ec, lw=lw, zorder=z, hatch=hatch))

    # potongan pelat: di sepanjang sumbu lengan
    draw_intervals(layer_intervals(fr["base_solid"]), 0.0, t_pock, "#3b4654", z=3)
    draw_intervals(layer_intervals(fr["upper_plate"]), t_pock, base_t, "#566476", z=3)
    # tandai zona kantong (antara pelat penuh atas dan pelat bawah)
    for a, b in layer_intervals(fr["pocket_union"]):
        ax.add_patch(Rectangle((a, t_pock), b - a, base_t - t_pock, fc="#e2e8f0", ec="#94a3b8", lw=0.5,
                               hatch="///", zorder=4))
    # cincin boss FC diproyeksikan ke potongan sepanjang sumbu: dari s = -21.9 .. +21.9, tinggi center_t
    b_half = 15.5 * math.sqrt(2)
    ax.add_patch(Rectangle((-b_half, base_t), 2 * b_half, p["center_t"] - base_t,
                           fc=C_CENTER, ec="#111827", lw=0.8, zorder=5))
    # rusuk
    ax.add_patch(Rectangle((p["rib_s0"], base_t), p["rib_s1"] - p["rib_s0"], p["rib_h"],
                           fc=C_RIB, ec="#9a5b00", lw=0.8, zorder=6))
    # post kamera & backstop & kamera (proyeksi ke bidang potong, garis putus)
    ax.add_patch(Rectangle((p["cam_post_x0"], 0), p["cam_post_x1"] - p["cam_post_x0"], p["cam_post_h"],
                           fc=C_POST, alpha=0.85, ec="#0f172a", lw=0.8, zorder=7))
    for poly in iter_polys(fr["backstop"]["profile_xz"]):
        xs, zs = poly.exterior.xy
        ax.fill(xs, zs, fc=C_BACK, alpha=0.25, ec=C_BACK, lw=1.2, ls=(0, (4, 2)), zorder=8)
    th = math.radians(p["cam_tilt_deg"]); hc = p["cam_half"]
    xp, zp = p["cam_pivot_x"], p["cam_pivot_z"]
    cxy = [(xp + u * math.cos(th) - w_ * math.sin(th), zp + u * math.sin(th) + w_ * math.cos(th))
           for u in (-hc, hc) for w_ in (-hc, hc)]
    hull = Polygon(cxy).convex_hull
    xs, ys = hull.exterior.xy
    ax.fill(xs, ys, fc=C_ACCENT, alpha=0.18, ec=C_ACCENT, lw=1.5, ls=(0, (5, 2)), zorder=8)
    lx = xp + (hc + p["lens_protrusion"]) * math.cos(th)
    lz = zp + (hc + p["lens_protrusion"]) * math.sin(th)
    ax.add_patch(Circle((lx, lz), p["lens_r"], fc="#1b1b1e", alpha=0.85, ec="none", zorder=9))
    ax.add_patch(Circle((xp, zp), 1.1, fc="white", ec=C_ACCENT, lw=1.2, zorder=10))

    # motor + bidang prop (referensi)
    z_prop = base_t + 13.0
    ax.add_patch(Rectangle((fr["motor_r"] - 7.5, base_t), 15, 8.0, fc=C_MOTOR, alpha=0.45, ec="none", zorder=5))
    ax.plot([fr["motor_r"] - 40, fr["motor_r"] + 42], [z_prop, z_prop], color=C_PROP, lw=1.3, ls=(0, (6, 3)), zorder=5)
    ax.text(fr["motor_r"] + 43, z_prop, "bidang putar prop 3\"\n(z = 15.8 dari bed)", fontsize=8, color=C_PROP, va="center")

    # label
    leader(ax, (-24, 0.6), (-40, -9.5), "Pelat dasar t = 2.8 mm\n(1.4 mm penuh + 1.4 mm berkantong)", fontsize=8.2, ha="left")
    leader(ax, (40, t_pock + 0.7), (26, -9.5), "Kantong massa 1.4 mm\n(di sisi atas pelat)", fontsize=8.2, ha="left")
    leader(ax, (50, base_t + 5.2), (52, 40.5), "Rusuk T-beam 3.6 × 6.0 mm\n(berhenti 11.4 mm sebelum pusat motor)", fontsize=8.2, ha="left")
    leader(ax, (-14, p["center_t"] - 0.3), (-40, 37.5), "Cincin boss FC 31×31, tinggi 4.0 mm\n(di atas pelat tengah 2.8 mm)", fontsize=8.2, ha="left")
    leader(ax, (p["cam_post_x0"] + 1.5, p["cam_post_h"] - 2.5), (-40, 27.5), "Post kamera, tinggi 20.5 mm\n(cetak vertikal dari bed, z 0..20.5)", fontsize=8.2, ha="left")
    leader(ax, (xp, zp), (64, 30), "Engsel kamera M2 (X = 29, Z = 17)", fontsize=8.2, ha="left")
    leader(ax, (xp + 7, zp + 6), (64, 14), "Kamera micro 19×19, tilt 20°", color=C_ACCENT, fontsize=8.2, ha="left")
    leader(ax, (fr["motor_r"] + 2, base_t + 14), (96, 22), "Motor 1404/1504 (ref.)\n+ prop 3\"", color="#374151", fontsize=8.2, ha="left")
    ax.text(fr["motor_r"] - 2, base_t - 4.2, "pad motor", fontsize=8, color="#374151", ha="center")
    ax.text(fr["motor_r"] - 10, -8.5, "", fontsize=8)

    # dimensi vertikal di kanan
    dim_arrow(ax, (s_pad_end - 4, 0), (s_pad_end - 4, base_t), "2.8", text_offset=(7.5, 0), fontsize=8)
    dim_arrow(ax, (s_pad_end + 3, 0), (s_pad_end + 3, rib_top), "8.8", text_offset=(6.5, 0), fontsize=8)
    dim_arrow(ax, (s_pad_end + 11, 0), (s_pad_end + 11, p["cam_post_h"]), "20.5", text_offset=(6.5, 0), fontsize=8)
    dim_arrow(ax, (s_pad_end + 19, 0), (s_pad_end + 19, z_prop), "15.8", text_offset=(6.5, 0), fontsize=8, color=C_PROP)
    dim_arrow(ax, (p["rib_s0"], rib_top + 2.5), (p["rib_s1"], rib_top + 2.5), "37.5", text_offset=(0, 2.2), fontsize=8)
    dim_arrow(ax, (-b_half, -5.2), (fr["motor_r"], -5.2), "R = 75.0 (pusat → sumbu motor)", text_offset=(38, -2.6), fontsize=8.5)
    ax.plot([0, 0], [-6.5, 44], color="#94a3b8", lw=0.6, ls=(0, (6, 3, 2, 3)), zorder=1)
    ax.text(1.2, -8.5, "pusat (s = 0)", fontsize=7.5, color="#6b7280")

    ax.text(-40, 45.5, "A–A  POTONGAN MEMANJANG SEPANJANG SUMBU LENGAN (45°)  ≈ SKALA 1:1",
            ha="left", fontsize=11, fontweight="bold")
    ax.set_xlim(-42, 126)
    ax.set_ylim(-16, 49)
    for sp in ax.spines.values():
        sp.set_visible(False)
    ax.set_xticks([]); ax.set_yticks([])

    # ---------- (b) B-B: penampang melintang lengan ----------
    ax2 = fig.add_subplot(gs[1, 0])
    ax2.set_aspect("equal")
    s_cut = 36.0
    sec = section_properties(p, s_cut)
    w = sec["w"]; t = base_t; br = sec["b_rib"]; h = sec["h_rib"]
    ax2.add_patch(Rectangle((-w / 2, 0), w, t_pock, fc="#3b4654", ec="#111827", lw=0.9))
    ax2.add_patch(Rectangle((-w / 2, t_pock), w, t - t_pock, fc="#566476", ec="#111827", lw=0.9))
    ax2.add_patch(Rectangle((-br / 2, t), br, h, fc=C_RIB, ec="#9a5b00", lw=0.9))
    # garis netral
    ax2.plot([-w / 2 - 1.5, w / 2 + 1.5], [sec["zbar"], sec["zbar"]], color="#111827", lw=0.7, ls="-.")
    pass
    dim_arrow(ax2, (-w / 2, -2.8), (w / 2, -2.8), f"w = {w:.1f}", text_offset=(0, -1.8), fontsize=8.5)
    dim_arrow(ax2, (-w / 2 - 3.2, 0), (-w / 2 - 3.2, t), f"t = {t:.1f}", text_offset=(-6.6, 0), fontsize=8)
    dim_arrow(ax2, (w / 2 + 4.2, t), (w / 2 + 4.2, t + h), f"h = {h:.1f}", text_offset=(7.2, 0), fontsize=8)
    dim_arrow(ax2, (-br / 2, t + h + 2.4), (br / 2, t + h + 2.4), f"b = {br:.1f}", text_offset=(0, 1.8), fontsize=8)
    ax2.text(0, -8.6, "B–B  PENAMPANG LENGAN pada s = 36 mm", ha="center", va="top", fontsize=10, fontweight="bold")
    ax2.text(0, -10.6, f"A = {sec['A']:.1f} mm² · I = {sec['I']:.0f} mm⁴ · Z_atas = {sec['Z_top']:.1f} mm³ · Z_bawah = {sec['Z_bot']:.1f} mm³",
             ha="center", va="top", fontsize=8.6)
    ax2.text(0, t + h + 5.2, "Rusuk T-beam (dicetak berdiri di atas pelat)", ha="center", fontsize=7.8, color="#9a5b00")
    ax2.text(0, -12.8, f"z̄ = {sec['zbar']:.2f} mm dari dasar · lapisan bawah 1.4 mm penuh, lapisan atas 1.4 mm berkantong di luar rusuk",
             ha="center", va="top", fontsize=7.6, color="#4b5563")
    ax2.set_xlim(-w / 2 - 11, w / 2 + 12)
    ax2.set_ylim(-18.0, t + h + 8.5)
    ax2.set_xticks([]); ax2.set_yticks([])
    for sp in ax2.spines.values():
        sp.set_visible(False)

    # ---------- (c) distribusi I(s) ----------
    ax3 = fig.add_subplot(gs[1, 1])
    ss = np.linspace(fr["s_root"], fr["motor_r"], 160)
    I = [section_properties(p, float(x))["I"] for x in ss]
    ax3.plot(ss, I, color="#2b6cb0", lw=2.3, label="I (mm⁴)")
    ax3.set_xlabel("s — jarak dari pusat ke arah motor (mm)")
    ax3.set_ylabel("I lentur (mm⁴)", color="#2b6cb0")
    ax3.tick_params(axis="y", colors="#2b6cb0")
    ax3.grid(True, color=C_GRID, lw=0.6)
    ax3.axvspan(p["rib_s0"], p["rib_s1"], color=C_RIB, alpha=0.18)
    ax3.axvline(fr["motor_r"], color=C_PROP, ls="--", lw=1.2)
    ax3.text(p["rib_s1"] + 1.0, max(I) * 0.9, "pad\nmotor", color=C_PROP, fontsize=7.5, va="top")
    ax3.text((p["rib_s0"] + p["rib_s1"]) / 2, max(I) * 0.9, "zona rusuk T-beam", color="#9a5b00", fontsize=8, ha="center", va="top")
    ax3.text(fr["s_root"] + 0.6, max(I) * 0.35, f"root s = {fr['s_root']:.1f}\nI = {I[0]:.0f} mm⁴", fontsize=7.8)
    ax3.set_title("Kekakuan lentur I(s) sepanjang lengan", fontsize=9.5, loc="left")

    fig.text(0.5, 0.968, "F3-ABS — PENAMPANG & STRUKTUR LENGAN", ha="center", va="top",
             fontsize=16, fontweight="bold", color="#111827")
    fig.text(0.5, 0.936, "Konstruksi T-beam: pelat 2.8 mm + rusuk 3.6×6.0 mm memberi I ≈ 337 mm⁴ dengan massa hanya 2.7 g per lengan",
             ha="center", va="top", fontsize=9.5, color="#4b5563")
    out = os.path.join(OUT, "04_cross_sections.jpg")
    fig.savefig(out, dpi=160, bbox_inches="tight", pad_inches=0.15)
    plt.close(fig)
    print("saved", out)


# ======================================================================================
# Gambar 5: bottom view
# ======================================================================================
def render_bottom_dimensions(fr):
    p = fr["params"]
    fig, ax = plt.subplots(figsize=(14, 12.2), dpi=160)
    ax.set_aspect("equal")
    lim = 108
    ax.set_xlim(-lim, lim)
    ax.set_ylim(-lim, lim - 6)
    for g in range(-100, 101, 10):
        ax.plot([g, g], [-lim, lim], color=C_GRID, lw=0.5, zorder=0)
        ax.plot([-lim, lim], [g, g], color=C_GRID, lw=0.5, zorder=0)

    for (mx, my) in fr["motors"]:
        ax.add_patch(Circle((mx, my), p["prop_dia"] / 2, fill=False, ec=C_PROP, lw=0.9, ls=(0, (5, 3)), zorder=1))

    # tampilan bawah = pelat bawah penuh (tanpa kantong terlihat) + semua lubang tembus
    draw_geom_2d(ax, fr["base_plate"], "#3b4654", edgecolor="#111827", lw=0.8, zorder=2)
    holes = unary_union(fr["motor_holes"] + fr["fc_holes"] + fr["strap_slots"] + fr["zip_slots"] + fr["ant_slots"])
    draw_geom_2d(ax, holes, "white", edgecolor="#111827", lw=0.6, zorder=4)
    # backstop & post proyeksi (dari atas, putus-putus)
    for po in fr["posts"]:
        xs, ys = po.exterior.xy
        ax.plot(xs, ys, color=C_POST, lw=1.0, ls=(0, (3, 2)), zorder=5)
    bx0, by0, bx1, by1 = fr["backstop"]["profile_xz"].bounds
    ax.add_patch(Rectangle((bx0, -p["backstop_w"] / 2), bx1 - bx0, p["backstop_w"],
                           fill=False, ec=C_BACK, lw=1.0, ls=(0, (3, 2)), zorder=5))
    # rusuk (proyeksi)
    for r in iter_polys(unary_union(fr["rib_solids"])):
        xs, ys = r.exterior.xy
        ax.plot(xs, ys, color=C_RIB, lw=1.0, ls=(0, (4, 2)), zorder=5)

    # dimensi lubang FC (satu sumbu tiap pola agar tidak tumpang tindih)
    h = 25.5 / 2
    dim_arrow(ax, (-h, -h), (h, -h), "25.5", text_offset=(0, -3.4), fontsize=8.5)
    dim_arrow(ax, (h, -h), (h, h), "25.5", text_offset=(5.0, 0), fontsize=8.5)
    h2 = 20.0 / 2
    dim_arrow(ax, (-h2, h2), (h2, h2), "20.0", text_offset=(0, 3.2), fontsize=8.5)
    dim_arrow(ax, (-h2, -h2), (-h2, h2), "20.0", text_offset=(-5.0, 0), fontsize=8.5)

    # pad motor & pola 9x9
    m = fr["motors"][0]
    pq = p["motor_patterns"][0] / 2
    dim_arrow(ax, (m[0] - pq, m[1] - pq - 6), (m[0] + pq, m[1] - pq - 6), "9.0", text_offset=(0, -3.0), fontsize=8)
    dim_arrow(ax, (m[0] + pq + 6, m[1] - pq), (m[0] + pq + 6, m[1] + pq), "9.0", text_offset=(4.2, 0), fontsize=8)
    dim_arrow(ax, (m[0] - p["pad_r"], m[1] + p["pad_r"] + 7), (m[0] + p["pad_r"], m[1] + p["pad_r"] + 7),
              f"Ø{2*p['pad_r']:.1f}", text_offset=(0, 3.2), fontsize=8)

    # wheelbase
    dim_arrow(ax, fr["motors"][3], fr["motors"][1], "wheelbase 150", color=C_DIM, fontsize=9.5,
              text_offset=(-30, -22), rotation=45)

    # strap slot
    dim_arrow(ax, (-p["strap_x_len"] / 2, p["strap_y"] + 6), (p["strap_x_len"] / 2, p["strap_y"] + 6), "22.0",
              text_offset=(0, 3.0), fontsize=8)
    dim_arrow(ax, (-p["strap_x_len"] / 2 - 5, p["strap_y"] - p["strap_w"] / 2),
              (-p["strap_x_len"] / 2 - 5, p["strap_y"] + p["strap_w"] / 2), "2.6", text_offset=(-5, 0), fontsize=8)
    dim_arrow(ax, (-30, -p["strap_y"]), (-30, p["strap_y"]), "35.0", text_offset=(-5, 0), fontsize=8)

    # zip tie & antenna
    a = math.radians(45)
    sc = p["zip_s"][0]
    leader(ax, (sc * math.cos(a), -sc * math.sin(a)), (-96, -78),
           "Slot zip-tie 4.5 × 1.8 mm, 2 per lengan\n(s = 54 dan 60 mm dari pusat)", fontsize=8.5)
    leader(ax, (p["ant_x"][0] + 2, -5), (-96, -58), "Slot antena 4.0 × 1.8 mm\n(X = −20…−16, Y = ±5)", fontsize=8.5)
    leader(ax, (0, 18), (-96, 82), "Tepi pelat bawah TANPA kantong:\ncetak rata di bed, adesi maksimum", fontsize=8.5)
    leader(ax, (m[0] - 3, m[1] - 3), (44, 76), "4 × lubang motor Ø2.4 (M2)\npola 9×9 mm di tiap pad", fontsize=8.5)
    leader(ax, (0, -h), (48, -66), "Lubang FC: 2 pola sekaligus\n20×20 & 25.5×25.5 (M2)\ndi pelat tengah t = 4.0 mm", fontsize=8.5)
    leader(ax, (p["cam_post_x1"] - 1, 10.5), (66, 64), "Post kamera (tampak dari bawah)", color=C_POST, fontsize=8.5)

    ax.plot([-lim, lim], [0, 0], color="#94a3b8", lw=0.6, ls=(0, (8, 4, 2, 4)), zorder=1)
    ax.plot([0, 0], [-lim, lim], color="#94a3b8", lw=0.6, ls=(0, (8, 4, 2, 4)), zorder=1)

    fig.text(0.5, 0.975, "F3-ABS — TAMPA BAWAH (BOTTOM VIEW): LUBANG & SLOT", ha="center", va="top",
             fontsize=16, fontweight="bold", color="#111827")
    fig.text(0.5, 0.948, "Permukaan bawah rata (tanpa kantong) untuk adesi cetak maksimum ke bed · semua lubang tembus · "
                         "satuan mm", ha="center", va="top", fontsize=9.5, color="#4b5563")
    out = os.path.join(OUT, "05_bottom_dimensions.jpg")
    fig.savefig(out, dpi=160, bbox_inches="tight", pad_inches=0.15)
    plt.close(fig)
    print("saved", out)


# ======================================================================================
# Gambar 6: layout komponen & validasi prop
# ======================================================================================
def render_layout_validation(fr, res):
    p = fr["params"]
    fig, (ax, ax2) = plt.subplots(1, 2, figsize=(15.5, 8.4), dpi=160,
                                  gridspec_kw=dict(width_ratios=[2.05, 1.0]))
    ax.set_aspect("equal")
    lim = 118
    ax.set_xlim(-lim, lim)
    ax.set_ylim(-lim, lim)

    # frame (abu)
    draw_geom_2d(ax, fr["base_plate"], "#cbd5e1", edgecolor="#64748b", lw=0.6, zorder=2)
    draw_geom_2d(ax, fr["boss_solid"], "#94a3b8", edgecolor="#475569", lw=0.4, zorder=2.5)
    draw_geom_2d(ax, unary_union(fr["motor_holes"] + fr["fc_holes"] + fr["strap_slots"] + fr["zip_slots"] + fr["ant_slots"]),
                 "white", edgecolor="#94a3b8", lw=0.4, zorder=3)
    for r in fr["ribs"]:
        draw_geom_2d(ax, r, "#f6c177", edgecolor="#b45309", lw=0.5, zorder=3)
    for po in fr["posts"]:
        draw_geom_2d(ax, po, "#93c5fd", edgecolor="#1e40af", lw=0.5, zorder=4)
    for poly in iter_polys(fr["backstop"]["profile_xz"]):
        xs, zs = poly.exterior.xy
        ax.plot(xs, zs, color=C_BACK, lw=1.0, zorder=4)

    # props 3" (cakram) + bilah
    for i, (mx, my) in enumerate(fr["motors"]):
        ax.add_patch(Circle((mx, my), p["prop_dia"] / 2, fill=True, fc=C_PROP, alpha=0.16, ec=C_PROP, lw=1.3, ls=(0, (6, 3)), zorder=5))
        ang = math.radians(ARM_ANGLES[i] + 30)
        r = p["prop_dia"] / 2
        for sgn in (1, -1):
            # bilah sebagai elips sempit
            ts = np.linspace(0, 2 * np.pi, 30)
            u = r * np.cos(ts)
            v = r * 0.11 * np.sin(ts)
            xs = mx + sgn * (u * math.cos(ang) - v * math.sin(ang))
            ys = my + sgn * (u * math.sin(ang) + v * math.cos(ang))
            ax.fill(xs, ys, color=C_PROP, alpha=0.55, lw=0.4, ec="#9a3412", zorder=6)
        # motor
        ax.add_patch(Circle((mx, my), 9.15, fc=C_MOTOR, alpha=0.8, ec="#111827", lw=0.6, zorder=7))
        ax.add_patch(Circle((mx, my), 3.0, fc="#ced4da", ec="#111827", lw=0.4, zorder=8))

    # kamera 19x19 proyeksi
    th = math.radians(p["cam_tilt_deg"]); hc = p["cam_half"]
    xp = p["cam_pivot_x"]
    cxy = [(xp + u * math.cos(th) - w_ * math.sin(th), 0) for u in (-hc, hc) for w_ in (-hc, hc)]
    xmin, xmax = min(c[0] for c in cxy), max(c[0] for c in cxy)
    ax.add_patch(Rectangle((xmin, -hc), xmax - xmin, 2 * hc, fc=C_ACCENT, alpha=0.25, ec=C_ACCENT, lw=1.4, zorder=9))
    ax.add_patch(Circle((xp + (hc + p["lens_protrusion"]) * math.cos(th), 0), p["lens_r"],
                        fc="#1b1b1e", alpha=0.8, ec="none", zorder=9))
    # baterai + strap
    ax.add_patch(FancyBboxPatch((-38, -11.5), 58, 23, boxstyle="round,pad=0.5,rounding_size=3",
                                fc=C_BATT, alpha=0.25, ec=C_BATT, lw=1.5, ls=(0, (5, 2)), zorder=8))
    ax.text(-9, 0, "BATERAI\n3S/4S 450–650 mAh\n(±55 × 23 × 18 mm)\ndi atas blok tengah,\ndiikat 2 strap", ha="center", va="center",
            fontsize=7.8, color="#3f6212", zorder=10)
    ax.text(-9, 17.5, "strap", fontsize=7, color="#3f6212", ha="center")

    # jarak kritis
    # 1) jarak bilah ke koridor kamera
    px, py = fr["motors"][0]
    # titik terdekat cakram ke kotak kamera
    rect = box(xmin, -hc, xmax, hc)
    pt = Point(px, py)
    nearest = rect.exterior.interpolate(rect.exterior.project(pt))
    d = pt.distance(nearest)
    # bila pusat di luar, jarak pusat-kotak = d; jarak bilah = d - r
    leader(ax, ((nearest.x + px) / 2, (nearest.y + py) / 2), (60, 66),
           f"Jarak bilah prop ke kamera\n≈ {res['validation']['clearance_prop_to_camera_assembly_mm']:.1f} mm (termasuk lensa; aman > 5 mm)",
           color=C_ACCENT, fontsize=8.5)
    # 2) jarak bilah ke badan tengah
    center_box = rounded_square(p["center_size"], p["center_r"])
    nearest2 = center_box.exterior.interpolate(center_box.exterior.project(pt))
    leader(ax, ((nearest2.x + px) / 2, (nearest2.y + py) / 2), (-112, 68),
           f"Jarak bilah ke badan tengah\n≈ {res['validation']['clearance_prop_to_center_body_mm']:.1f} mm", fontsize=8.5)
    # 3) gap antar prop bersebelahan
    dim_arrow(ax, fr["motors"][0], fr["motors"][3], "106.1 mm pusat–pusat\n(gap bilah 29.9 mm)", fontsize=8, text_offset=(-4, 8), color="#475569")
    # 4) batas frame vs cakram
    ax.add_patch(Circle((0, 0), 113.1, fill=False, ec="#94a3b8", lw=0.8, ls=(0, (2, 3)), zorder=1))

    # panel kanan: daftar validasi
    ax2.axis("off")
    ax2.set_xlim(0, 10); ax2.set_ylim(0, 10)
    ax2.text(0.0, 9.85, "VALIDASI PROP 3\" (76.2 mm)", fontsize=11.5, fontweight="bold", color="#111827", va="top")
    v = res["validation"]
    items = [
        ("Wheelbase diagonal", f"{p['wheelbase']:.0f} mm (True-X 45°)", True),
        ("Radius pusat → motor", f"{v['motor_radius']:.1f} mm", True),
        ("Jarak pusat motor bersebelahan", f"{v['adjacent_motor_spacing']:.1f} mm", True),
        ("Gap ujung bilah bersebelahan", f"{v['prop_tip_gap_adjacent_mm']:.1f} mm", True),
        ("Radius luar cakram prop", f"{v['prop_tip_radius']:.1f} mm", True),
        ("Radius luar frame (sudut pad)", f"{v['frame_max_radius']:.1f} mm", True),
        ("Frame di dalam cakram prop", "YA — 50.9 mm ruang", v["frame_inside_prop_disc"]),
        ("Jarak bilah → badan tengah", f"{v['clearance_prop_to_center_body_mm']:.1f} mm", v["clearance_prop_to_center_body_mm"] > 4),
        ("Jarak bilah → kamera/post", f"{v['clearance_prop_to_camera_assembly_mm']:.1f} mm", v["clearance_prop_to_camera_assembly_mm"] > 4),
        ("Bidang prop di atas pad", "13.0 mm (z = 15.8)", True),
        ("Bidang prop di atas rusuk", f"{v['prop_plane_above_rusuk_mm']:.1f} mm", v["prop_plane_above_rusuk_mm"] > 3),
        ("Pad motor di dalam cakram", "YA (84.2 < 113.1)", v["pad_inside_prop_disc"]),
        ("Tinggi maks kamera di atas bed", f"{v['camera_max_z_mm']:.1f} mm", True),
        ("Ujung lensa (X)", f"{v['lens_tip_x_mm']:.1f} mm dari pusat", True),
        ("Pola motor", "9×9 M2 (1404/1504)", True),
        ("Pola FC", "20×20 & 25.5×25.5 M2", True),
    ]
    y = 9.35
    for name, val, ok in items:
        mark = "✔" if ok else "✘"
        col = "#15803d" if ok else "#b91c1c"
        ax2.text(0.0, y, mark, fontsize=10, color=col, va="center", fontweight="bold")
        ax2.text(0.5, y, name, fontsize=8.4, color="#1f2937", va="center")
        ax2.text(9.9, y, val, fontsize=8.4, color="#111827", va="center", ha="right", fontweight="bold")
        y -= 0.56

    # ringkasan massa
    ax2.text(0.0, 0.42, f"Massa frame: {res['mass']['total_g']:.2f} g  (ABS, 100% infill, tanpa baut/elektronik)",
             fontsize=9.2, fontweight="bold", color="#111827")
    ax2.text(0.0, 0.05, "Gambar berskala; garis titik-titik = radius cakram prop terluar 113.1 mm.",
             fontsize=7.6, color="#6b7280")

    fig.text(0.5, 0.975, "F3-ABS — LAYOUT KOMPONEN & VALIDASI BALING-BALING 3 INCI", ha="center", va="top",
             fontsize=16, fontweight="bold", color="#111827")
    fig.text(0.5, 0.945, "Kamera 19×19 (tilt 20°) di antara keempat cakram prop tanpa mengganggu sapuan bilah · "
                         "baterai di atas cincin boss FC pada pelat tengah", ha="center", va="top", fontsize=9.3, color="#4b5563")
    fig.subplots_adjust(left=0.02, right=0.99, top=0.9, bottom=0.03, wspace=0.05)
    out = os.path.join(OUT, "06_exploded_layout.jpg")
    fig.savefig(out, dpi=160, bbox_inches="tight", pad_inches=0.15)
    plt.close(fig)
    print("saved", out)


# ======================================================================================
# Gambar 7: grafik simulasi
# ======================================================================================
def render_simulation(res):
    fig = plt.figure(figsize=(15.5, 10.2), dpi=160)
    gs = fig.add_gridspec(2, 2, left=0.065, right=0.935, top=0.89, bottom=0.105, hspace=0.42, wspace=0.3)
    C1, C2, C3, C4 = "#1d3557", "#e63946", "#2a9d8f", "#e9a23b"

    # (a) massa komponen
    ax = fig.add_subplot(gs[0, 0])
    m = res["mass"]
    names = {"pelat_dasar": "Pelat lengan+pad (termasuk kantong)",
             "badan_atas": "Cincin boss FC",
             "rusuk": "Rusuk T-beam", "post_kamera": "Post kamera", "backstop": "Backstop + gusset"}
    keys = list(names.keys())
    vals = [m["volumes"][k] * RHO_ABS for k in keys]
    cols = [C_BASE, C_CENTER, C_RIB, C_POST, C_BACK]
    bars = ax.barh([names[k] for k in keys][::-1], vals[::-1], color=cols[::-1], edgecolor="none", height=0.62)
    for b, v in zip(bars, vals[::-1]):
        ax.text(v + 0.12, b.get_y() + b.get_height() / 2, f"{v:.2f} g", va="center", fontsize=8.5)
    ax.set_xlim(0, max(vals) * 1.25)
    ax.set_xlabel("massa (g) — ABS 1.04 g/cm³, 100% infill")
    ax.set_title(f"(a) Distribusi massa — total {m['total_g']:.2f} g", loc="left")
    ax.grid(axis="x", color=C_GRID, lw=0.6)
    ax.set_axisbelow(True)

    # (b) sweep tebal pelat
    ax = fig.add_subplot(gs[0, 1])
    st = res["sweep_base_t"]
    x = [r["base_t"] for r in st]
    ax.plot(x, [r["mass_g"] for r in st], "-o", ms=3.5, color=C1, lw=2, label="massa (g)")
    ax.set_xlabel("tebal pelat dasar, t (mm)")
    ax.set_ylabel("massa total (g)", color=C1)
    ax.tick_params(axis="y", colors=C1)
    ax.grid(True, color=C_GRID, lw=0.6)
    ax2 = ax.twinx()
    ax2.plot(x, [r["delta_high_mm"] for r in st], "-s", ms=3.5, color=C2, lw=2, label="defleksi impak 100 g (mm)")
    ax2.plot(x, [r["sigma_high_MPa"] / 5 for r in st], "--^", ms=3.5, color=C3, lw=1.8, label="σ impak 100 g / 5 (MPa)")
    ax2.set_ylabel("defleksi (mm) · σ/5 (MPa)", color=C2)
    ax2.tick_params(axis="y", colors=C2)
    ax.axvline(2.8, color="#111827", ls=":", lw=1.4)
    ax.text(2.86, max(r["mass_g"] for r in st) * 0.99, "dipilih\n2.8 mm", fontsize=8, va="top")
    h1, l1 = ax.get_legend_handles_labels(); h2, l2 = ax2.get_legend_handles_labels()
    ax.legend(h1 + h2, l1 + l2, fontsize=7.2, loc="upper center", bbox_to_anchor=(0.5, -0.17),
              ncol=3, frameon=False)
    ax.set_title("(b) Simulasi ukuran: tebal pelat", loc="left")

    # (c) sweep tinggi rusuk
    ax = fig.add_subplot(gs[1, 0])
    sr = res["sweep_rib_h"]
    x = [r["rib_h"] for r in sr]
    ax.plot(x, [r["mass_g"] for r in sr], "-o", ms=3.2, color=C1, lw=2, label="massa (g)")
    ax.set_xlabel("tinggi rusuk, h (mm)")
    ax.set_ylabel("massa total (g)", color=C1)
    ax.tick_params(axis="y", colors=C1)
    ax.grid(True, color=C_GRID, lw=0.6)
    ax2 = ax.twinx()
    ax2.plot(x, [r["freq_Hz"] for r in sr], "-s", ms=3.2, color=C3, lw=2, label="frekuensi lentur lengan (Hz)")
    ax2.plot(x, [r["sigma_high_MPa"] * 2 for r in sr], "--^", ms=3.2, color=C2, lw=1.8, label="σ impak 100 g ×2 (MPa)")
    ax2.set_ylabel("frekuensi (Hz) / tegangan×2", color=C3)
    ax2.tick_params(axis="y", colors=C3)
    ax.axvline(6.0, color="#111827", ls=":", lw=1.4)
    ax.text(6.12, min(r["mass_g"] for r in sr) + 0.12, "dipilih 6.0 mm\n→ 188 Hz", fontsize=8, va="bottom")
    h1, l1 = ax.get_legend_handles_labels(); h2, l2 = ax2.get_legend_handles_labels()
    ax.legend(h1 + h2, l1 + l2, fontsize=7.4, loc="upper left", frameon=False)
    ax.set_title("(c) Simulasi ukuran: tinggi rusuk T-beam", loc="left")

    # (d) tegangan vs kekuatan / beban
    ax = fig.add_subplot(gs[1, 1])
    b = res["bending"]
    labels = ["Dorong\nmaks 320 g", "Impak\n30 g", "Impak\n100 g"]
    sig = [b["thrust"]["sigma_top"], b["impact_low"]["sigma_top"], b["impact_high"]["sigma_top"]]
    bars = ax.bar(labels, sig, color=[C3, C3, C2], width=0.55, edgecolor="none")
    for bb, s_ in zip(bars, sig):
        ax.text(bb.get_x() + bb.get_width() / 2, s_ + 0.4, f"{s_:.1f} MPa", ha="center", fontsize=8.5)
    ax.axhline(res["mat"]["sigma_allow_fatigue"], color=C1, ls="--", lw=1.5)
    ax.text(-0.42, res["mat"]["sigma_allow_fatigue"] + 0.4, "batas aman lelah 7 MPa", fontsize=7.4, ha="left", color=C1)
    ax.axhline(res["mat"]["sigma_allow_static"], color="#6b7280", ls="--", lw=1.5)
    ax.text(2.42, res["mat"]["sigma_allow_static"] + 0.4, "batas aman statis 15 MPa (SF 2)", fontsize=7.4, ha="right", color="#6b7280")
    ax.axhline(res["mat"]["sigma_y"], color="#b91c1c", ls="-.", lw=1.5)
    ax.text(2.42, res["mat"]["sigma_y"] + 0.5, "yield ABS FDM ≈ 30 MPa", fontsize=7.4, ha="right", color="#b91c1c")
    ax.set_ylim(0, res["mat"]["sigma_y"] * 1.22)
    ax.set_ylabel("tegangan lentur serat atas di root (MPa)")
    ax.set_title("(d) Tegangan vs batas material (ABS FDM)", loc="left")
    ax.grid(axis="y", color=C_GRID, lw=0.6)
    ax.set_axisbelow(True)
    ax.text(0.02, 0.60, f"SF impak 100 g vs yield: {b['SF_yield_impact_high']:.2f}\n"
                         f"SF impak 30 g vs yield: {b['SF_yield_impact_low']:.2f}\n"
                         f"Frekuensi lentur: {res['vibration']['f_arm_Hz']:.0f} Hz\n"
                         f"Frekuensi yaw (estimasi): {res['vibration']['f_yaw_est_Hz']:.0f} Hz\n"
                         f"Defleksi dorong maks: {b['thrust']['delta']:.2f} mm ({b['thrust']['theta_deg']:.2f}°)",
             transform=ax.transAxes, fontsize=8, va="top",
             bbox=dict(boxstyle="round,pad=0.35", fc="#f8fafc", ec="#cbd5e1"))

    fig.text(0.5, 0.968, "F3-ABS — HASIL SIMULASI UKURAN & STRUKTUR", ha="center", va="top",
             fontsize=17, fontweight="bold", color="#111827")
    fig.text(0.5, 0.936, "Model balok kantilever bertingkat (E = 2000 MPa, ABS FDM) · beban impak 30 g dan 100 g di ujung lengan",
             ha="center", va="top", fontsize=9.8, color="#4b5563")
    out = os.path.join(OUT, "07_simulation.jpg")
    fig.savefig(out, dpi=160, bbox_inches="tight", pad_inches=0.15)
    plt.close(fig)
    print("saved", out)


# ======================================================================================
# Gambar 8: tampak depan & samping
# ======================================================================================
def render_front_side(fr):
    p = fr["params"]
    base_t = p["base_t"]
    z_prop = base_t + 13.0
    th = math.radians(p["cam_tilt_deg"]); hc = p["cam_half"]
    xp, zp = p["cam_pivot_x"], p["cam_pivot_z"]
    lx = xp + (hc + p["lens_protrusion"]) * math.cos(th)
    lz = zp + (hc + p["lens_protrusion"]) * math.sin(th)
    cxy = [(xp + u * math.cos(th) - w_ * math.sin(th), zp + u * math.sin(th) + w_ * math.cos(th))
           for u in (-hc, hc) for w_ in (-hc, hc)]
    hull = Polygon(cxy).convex_hull
    cam_xs, cam_ys = hull.exterior.xy
    b = fr["bbox"]
    cs = p["boss_size"] / 2

    def height_gauge(ax, x0, ymax):
        """Garis tinggi di sisi kanan dengan label tiap level z."""
        ticks = [(0.0, "0 (bed)"), (base_t, f"{base_t:.1f}"), (p["center_t"], f"{p['center_t']:.1f}"),
                 (fr["rib_top"], f"{fr['rib_top']:.1f}"), (z_prop, f"{z_prop:.1f}"),
                 (p["cam_post_h"], f"{p['cam_post_h']:.1f}"), (fr["backstop"]["z_top"], f"{fr['backstop']['z_top']:.1f}")]
        ax.plot([x0, x0], [0, ticks[-1][0] + 1], color="#64748b", lw=0.9, zorder=1)
        used = []
        for z, lab in ticks:
            ax.plot([x0 - 1.2, x0 + 1.2], [z, z], color="#64748b", lw=0.9, zorder=1)
            # hindari label bertumpuk
            yy = z
            while any(abs(yy - u) < 2.1 for u in used):
                yy += 2.1
            used.append(yy)
            ax.text(x0 + 2.2, yy, lab, fontsize=7.8, va="center", color="#334155", zorder=12)
        ax.text(x0 + 2.2, ticks[-1][0] + 3.2, "z (mm)", fontsize=7.5, color="#64748b")

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(14.5, 9.6), dpi=160,
                                   gridspec_kw=dict(height_ratios=[1.0, 1.0], hspace=0.28))

    # =============== TAMPAK DEPAN (bidang XZ, dilihat dari depan; sumbu horizontal = Y) ===============
    ax1.set_aspect("equal")
    # pelat (lebar = 2*bbox)
    ax1.add_patch(Rectangle((b[0], 0), b[2] - b[0], base_t, fc="#3b4654", ec="#111827", lw=0.8, zorder=3))
    # lapisan berkantong tipis (tidak tampak dari depan karena di atas ditutup tepi 2.5 mm) — lewati
    # rusuk 4 lengan: 2 depan (y = -s/√2 dan +s/√2 ...), tampak sebagai batang di kiri & kanan
    for sgn in (-1, 1):
        ax1.add_patch(Rectangle((sgn * p["rib_s0"] / math.sqrt(2), base_t),
                                (p["rib_s1"] - p["rib_s0"]) / math.sqrt(2), p["rib_h"],
                                fc=C_RIB, ec="#9a5b00", lw=0.7, zorder=5))
    # cincin boss FC
    ax1.add_patch(Rectangle((-cs, base_t), p["boss_size"], p["center_t"] - base_t,
                            fc=C_CENTER, ec="#111827", lw=0.8, zorder=6))
    # post kamera (dua post di |y| 9.5..12.3) — tampak sebagai dua tiang
    for sgn in (-1, 1):
        y0 = sgn * p["cam_gap"] / 2 if sgn > 0 else -p["cam_gap"] / 2 - p["cam_post_t"]
        ax1.add_patch(Rectangle((y0, 0), p["cam_post_t"], p["cam_post_h"], fc=C_POST, ec="#0f172a", lw=0.7, zorder=7))
    # kamera 19x19 di antara post (tampak depan: proyeksi XZ → lebarnya = lebar kamera 19 mm)
    ax1.add_patch(Rectangle((-hc, cxy[0][1]), 2 * hc, max(c[1] for c in cxy) - min(c[1] for c in cxy),
                            fc=C_ACCENT, alpha=0.30, ec=C_ACCENT, lw=1.4, ls=(0, (4, 2)), zorder=8))
    ax1.add_patch(Circle((0, lz), p["lens_r"], fc="#1b1b1e", alpha=0.85, ec="none", zorder=9))
    # motor + bidang prop
    for (mx, my) in fr["motors"]:
        ax1.add_patch(Rectangle((my - 7.5, base_t), 15, 8, fc=C_MOTOR, alpha=0.5, ec="none", zorder=5))
    ax1.plot([-101, 101], [z_prop, z_prop], color=C_PROP, lw=1.3, ls=(0, (6, 3)), zorder=4)
    ax1.text(-100, z_prop + 1.2, f"bidang putar prop 3\" — z = {z_prop:.1f} mm", fontsize=8, color=C_PROP)
    # lebar antar motor
    dim_arrow(ax1, (-75, -5.0), (75, -5.0), "150 mm wheelbase diagonal → proyeksi 106.1 mm antar motor kiri–kanan (pusat motor di ±53.0)",
              fontsize=8.3, text_offset=(0, -2.8), color=C_DIM)
    dim_arrow(ax1, (-b[2], -10.5), (b[2], -10.5), f"lebar total {2*b[2]:.1f} mm", fontsize=8.3,
              text_offset=(0, -2.6), color=C_DIM)
    height_gauge(ax1, 100, 40)
    ax1.text(-100, 36.5, "(1) TAMPAK DEPAN — proyeksi XZ (dilihat dari depan, horizontal = sumbu Y)",
             fontsize=11, fontweight="bold")
    ax1.text(-100, -19.5, "Kamera 19×19 berada di antara dua post; tinggi terendah kamera 4.8 mm di atas bed → bebas dari tanah.",
             fontsize=7.8, color="#6b7280")
    ax1.set_xlim(-104, 132)
    ax1.set_ylim(-22.5, 40)

    # =============== TAMPAK SAMPING (bidang YZ; horizontal = X, depan ke kanan) ===============
    ax2.set_aspect("equal")
    ax2.add_patch(Rectangle((b[0], 0), b[2] - b[0], base_t, fc="#3b4654", ec="#111827", lw=0.8, zorder=3))
    # rusuk (tampak samping: lengan depan & belakang, panjang = (rib_s1-rib_s0)/√2)
    for sgn in (-1, 1):
        ax2.add_patch(Rectangle((sgn * p["rib_s0"] / math.sqrt(2) if sgn > 0 else -p["rib_s1"] / math.sqrt(2),
                                 base_t), (p["rib_s1"] - p["rib_s0"]) / math.sqrt(2), p["rib_h"],
                                fc=C_RIB, ec="#9a5b00", lw=0.7, zorder=5))
    # cincin boss FC
    ax2.add_patch(Rectangle((-cs, base_t), p["boss_size"], p["center_t"] - base_t,
                            fc=C_CENTER, ec="#111827", lw=0.8, zorder=6))
    # FC AIO di atas cincin boss (referensi)
    ax2.add_patch(Rectangle((-12.75, p["center_t"]), 25.5, 1.6, fc="#9ca3af", ec="#374151", lw=0.5, zorder=7))
    ax2.text(0, p["center_t"] + 3.2, "FC AIO 20×20 / 25.5 (ref.)", fontsize=7, ha="center", color="#374151")
    # baterai
    ax2.add_patch(FancyBboxPatch((-36, p["center_t"] + 4.0), 55, 15.0,
                                 boxstyle="round,pad=0.3,rounding_size=2.5",
                                 fc=C_BATT, alpha=0.32, ec=C_BATT, lw=1.3, zorder=6))
    ax2.text(-8.5, p["center_t"] + 11.5, "baterai 3S/4S 450–650 mAh (ref.)", fontsize=7.8,
             ha="center", va="center", color="#3f6212", zorder=8)
    # strap baterai (2 slot di pelat tengah → garis strap)
    for xs in (-p["strap_x_len"] / 2, p["strap_x_len"] / 2):
        ax2.plot([xs, xs], [p["center_t"], p["center_t"] + 19.8], color="#3f6212", lw=1.4, zorder=7)
    ax2.text(-p["strap_x_len"] / 2 - 1.0, p["center_t"] + 13.5, "strap", fontsize=7, color="#3f6212", ha="right")
    # post kamera + backstop + kamera + lensa
    ax2.add_patch(Rectangle((p["cam_post_x0"], 0), p["cam_post_x1"] - p["cam_post_x0"], p["cam_post_h"],
                            fc=C_POST, ec="#0f172a", lw=0.8, zorder=7))
    for poly in iter_polys(fr["backstop"]["profile_xz"]):
        xs_, zs_ = poly.exterior.xy
        ax2.fill(xs_, zs_, fc=C_BACK, ec="#0f172a", lw=0.8, zorder=8)
    ax2.fill(cam_xs, cam_ys, fc=C_ACCENT, alpha=0.30, ec=C_ACCENT, lw=1.5, ls=(0, (4, 2)), zorder=9)
    ax2.add_patch(Circle((lx, lz), p["lens_r"], fc="#1b1b1e", alpha=0.85, ec="none", zorder=10))
    ax2.add_patch(Circle((xp, zp), 1.1, fc="white", ec=C_ACCENT, lw=1.2, zorder=11))
    # motor
    for (mx, my) in fr["motors"]:
        ax2.add_patch(Rectangle((mx - 7.5, base_t), 15, 8, fc=C_MOTOR, alpha=0.5, ec="none", zorder=6))
    ax2.plot([-101, 101], [z_prop, z_prop], color=C_PROP, lw=1.3, ls=(0, (6, 3)), zorder=4)
    ax2.text(-100, z_prop + 1.2, f"bidang putar prop 3\" — z = {z_prop:.1f} mm", fontsize=8, color=C_PROP)
    # sudut kamera
    ax2.plot([xp, xp + 30], [zp, zp], color=C_DIM, lw=0.8, ls="-.", zorder=2)
    ax2.plot([xp, xp + 30 * math.cos(th)], [zp, zp + 30 * math.sin(th)], color=C_DIM, lw=0.8, ls="-.", zorder=2)
    ax2.add_patch(Arc((xp, zp), 78, 78, theta1=0, theta2=p["cam_tilt_deg"], color=C_DIM, lw=1.2, zorder=12))
    ax2.text(xp + 42, zp + 4.5, "20°", fontsize=9, color=C_DIM, zorder=13)
    # dimensi
    dim_arrow(ax2, (-b[2], -5.0), (b[2], -5.0), f"panjang total {2*b[2]:.1f} mm (ujung pad ke ujung pad)", fontsize=8.3,
              text_offset=(0, -2.8), color=C_DIM)
    dim_arrow(ax2, (-75, -10.5), (75, -10.5), "ujung belakang prop ... ujung depan prop = ±113.1 mm", fontsize=8.0,
              text_offset=(0, -2.6), color=C_PROP)
    leader(ax2, (p["cam_post_x1"] - 1, p["cam_post_h"] - 3), (-74, 33), "post kamera 20.5 mm\n(cetak vertikal)", fontsize=8)
    leader(ax2, (xp, zp), (-74, 27.5), "engsel kamera M2 (X = 29, Z = 17)", fontsize=8)
    leader(ax2, (lx, lz), (58, 33.5), "lensa", fontsize=8)
    leader(ax2, (30, fr["backstop"]["z_top"] - 1), (54, 27.5), "backstop miring 20°\n+ gusset", color=C_BACK, fontsize=8)
    height_gauge(ax2, 100, 40)
    ax2.text(-100, 36.5, "(2) TAMPAK SAMPING — proyeksi YZ (horizontal = sumbu X, depan ke kanan)",
             fontsize=11, fontweight="bold")
    ax2.text(-100, -19.5, "Kamera miring 20° ke atas; backstop miring menopang sisi belakang kamera; baterai di atas cincin boss FC.",
             fontsize=7.8, color="#6b7280")
    ax2.set_xlim(-104, 132)
    ax2.set_ylim(-22.5, 40)

    for a in (ax1, ax2):
        a.set_xticks([]); a.set_yticks([])
        for sp in a.spines.values():
            sp.set_visible(False)

    fig.text(0.5, 0.972, "F3-ABS — TAMPAK DEPAN & SAMPING (ELEVASI)", ha="center", va="top",
             fontsize=16, fontweight="bold", color="#111827")
    fig.text(0.5, 0.942, "Tinggi total 29.2 mm (puncak backstop) · bidang prop 15.8 mm di atas bed · kamera 19×19 pada tilt 20° · "
                         "z = 0 adalah permukaan bed cetak", ha="center", va="top", fontsize=9.3, color="#4b5563")
    fig.subplots_adjust(left=0.02, right=0.985, top=0.9, bottom=0.03)
    out = os.path.join(OUT, "08_front_side.jpg")
    fig.savefig(out, dpi=160, bbox_inches="tight", pad_inches=0.15)
    plt.close(fig)
    print("saved", out)


def main():
    fr = build_frame()
    with open(os.path.join(ROOT, "data", "analysis.json")) as f:
        res = json.load(f)
    assert abs(res["params"]["base_t"] - fr["params"]["base_t"]) < 1e-9, "analysis.json tidak sinkron; jalankan analysis.py dulu"
    render_iso(fr, "01_iso_atas.jpg", elev=40, azim=-58,
               title="F3-ABS — TAMPILAN ISOMETRIK ATAS",
               subtitle=f"Frame drone 3 inci True-X 150 mm, ABS FDM cetak 1 lembar, massa {fr['mass_total']:.1f} g — pelat {fr['params']['base_t']} mm + rusuk T-beam {fr['params']['rib_b']}×{fr['params']['rib_h']} mm",
               aspect_note="Tampilan solid dari geometri parametrik (scripts/geometry.py)")
    render_iso(fr, "02_iso_bawah.jpg", elev=-32, azim=-58,
               title="F3-ABS — TAMPILAN ISOMETRIK BAWAH",
               subtitle="Permukaan bawah rata (tanpa kantong) untuk adesi cetak · kantong 1.4 mm hanya di sisi atas pelat",
               aspect_note="Tampilan solid dari geometri parametrik (scripts/geometry.py)")
    render_iso(fr, "02b_iso_assembly.jpg", elev=34, azim=-52,
               title="F3-ABS — ISOMETRIK DENGAN KOMPONEN (REFERENSI)",
               subtitle="Motor 1404/1504 + prop 3\" · kamera micro 19×19 tilt 20° · baterai 3S/4S 450–650 mAh",
               show_extras=True, aspect_note="Komponen digambar semi-transparan sebagai referensi tata letak")
    render_top_dimensions(fr)
    render_sections(fr, res)
    render_bottom_dimensions(fr)
    render_layout_validation(fr, res)
    render_simulation(res)
    render_front_side(fr)


if __name__ == "__main__":
    main()
