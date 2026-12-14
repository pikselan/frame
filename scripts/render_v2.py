#!/usr/bin/env python3
"""F3-V2 — render gambar teknik (JPG) untuk varian dua pelat.

Output (design/):
  v2_01_iso_assembly.jpg   isometrik rakitan penuh
  v2_02_iso_bawah.jpg      isometrik bawah
  v2_03_bottom_dimensions.jpg  tampak atas pelat bawah + dimensi
  v2_04_top_plate.jpg      tampak atas pelat atas + dimensi
  v2_05_sections.jpg       penampang saluran (channel) + kurva I(s)
  v2_06_exploded.jpg       exploded: pelat bawah - stand-off - pelat atas
  v2_07_simulation.jpg     grafik simulasi
  v2_08_front_side.jpg     tampak depan & samping (elevasi)
"""
import json
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import render as R
from render import (C_BASE, C_POCKET, C_RIB, C_CENTER, C_POST, C_BACK,
                    C_ACCENT, C_DIM, C_GRID, C_PROP, C_MOTOR, C_CAM, C_BATT,
                    draw_geom_2d, dim_arrow, leader, iter_polys,
                    make_collection, poly_to_collection, box_faces,
                    cylinder_faces, prism_faces)
import geometry_v2 as G2
from geometry_v2 import build_frame_v2, ARM_ANGLES, motor_positions

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
OUT = os.path.join(ROOT, "design")
os.makedirs(OUT, exist_ok=True)

C_TOP = "#8d99ae"       # pelat atas
C_STANDOFF = "#adb5bd"  # stand-off
C_WINDOW = "#e9edf2"


# ============================================================ 3D helpers
def setup3d(ax, R_=72, zmax=50, elev=36, azim=-58, zoom=1.0):
    ax.set_xlim(-R_, R_)
    ax.set_ylim(-R_, R_)
    ax.set_zlim(-3, zmax)
    ax.set_box_aspect((2 * R_, 2 * R_, zmax + 3), zoom=zoom)
    ax.view_init(elev=elev, azim=azim)
    ax.set_axis_off()


def add_bottom_3d(ax, fr, alpha=1.0, show_pocket=True):
    p = fr["params"]
    faces, colors = [], []

    def add(geom, z0, z1, color):
        fs = prism_faces(geom, z0, z1)
        faces.extend(fs)
        colors.extend([color] * len(fs))

    add(fr["bottom_plate"], 0.0, p["base_t"], C_BASE)
    for w in fr["walls"]:
        add(w, p["base_t"], p["base_t"] + p["wall_h"], C_RIB)
    for post in fr["posts"]:
        add(post, 0.0, p["cam_post_h"], C_POST)
    # backstop (profil XZ diekstrusi y)
    bs = fr["backstop"]
    from export_stl import profile_prism_triangles
    tri = profile_prism_triangles(bs["profile_xz"], -bs["width"] / 2,
                                  bs["width"] / 2)
    for a, b, c in tri:
        faces.append([a, b, c])
        colors.append(C_BACK)
    ax.add_collection3d(make_collection(faces, colors, alpha))
    if show_pocket:
        pf = []
        for poly in iter_polys(fr["pocket_union"]):
            ring = list(poly.exterior.coords)[:-1]
            pf.append([(x, y, p["base_t"] + 0.02) for x, y in ring])
        ax.add_collection3d(make_collection(pf, [C_POCKET] * len(pf),
                                            alpha, "none", 0))


def add_standoffs_3d(ax, fr, alpha=1.0, dz=0.0):
    p = fr["params"]
    z0, z1 = p["base_t"] + dz, p["base_t"] + p["standoff_h"] + dz
    faces, colors = [], []
    for (sx, sy) in fr["standoffs"]:
        fs = cylinder_faces(sx, sy, 2.0, z0, z1, 20)
        faces.extend(fs)
        colors.extend([C_STANDOFF] * len(fs))
        # kepala/mur
        for zz, hh in [(z0 - 1.6, 1.6), (z1, 1.6)]:
            fs2 = cylinder_faces(sx, sy, 3.6 / 2, zz, zz + hh, 6)
            faces.extend(fs2)
            colors.extend(["#6c757d"] * len(fs2))
    ax.add_collection3d(make_collection(faces, colors, alpha))


def add_top_3d(ax, fr, alpha=1.0, dz=0.0):
    p = fr["params"]
    z0 = p["base_t"] + p["standoff_h"] + dz
    ax.add_collection3d(poly_to_collection(fr["top_plate"], z0,
                                           z0 + p["top_t"], C_TOP, alpha))


def add_camera_v2_3d(ax, fr, alpha=0.95):
    R.add_camera_3d(ax, fr, alpha)


def add_props_v2_3d(ax, fr, alpha=0.28):
    R.add_props_3d(ax, fr, alpha)


def add_battery_v2_3d(ax, fr, alpha=0.5):
    p = fr["params"]
    z0 = p["base_t"] + p["standoff_h"] + p["top_t"] + 0.2
    ax.add_collection3d(make_collection(
        box_faces(-36, 19, -11.5, 11.5, z0, z0 + 18.0),
        [C_BATT] * 6, alpha, "#00000030", 0.15))


def legend3d(fig, lines, x=0.035, y0=None):
    y = y0 if y0 is not None else 0.035 + 0.021 * len(lines)
    for txt, col in lines:
        fig.patches.append(Rectangle((x, y - 0.008), 0.012, 0.014,
                                     transform=fig.transFigure,
                                     facecolor=col, edgecolor="none"))
        fig.text(x + 0.02, y, txt, fontsize=8.5, va="center", color="#374151")
        y -= 0.021


def iso(fig_fn, filename, elev, azim, title, subtitle, lines, zoom=1.0,
        aspect=None):
    fig = plt.figure(figsize=(12, 8.2), dpi=160)
    ax = fig.add_axes([0.06, 0.13, 0.88, 0.76], projection="3d")
    ax.set_facecolor("none")
    fig_fn(ax)
    setup3d(ax, elev=elev, azim=azim, zoom=zoom)
    fig.text(0.5, 0.955, title, ha="center", va="top", fontsize=17,
             fontweight="bold", color="#111827")
    fig.text(0.5, 0.92, subtitle, ha="center", va="top", fontsize=10,
             color="#4b5563")
    legend3d(fig, lines)
    if aspect:
        fig.text(0.975, 0.03, aspect, ha="right", va="bottom", fontsize=8,
                 color="#6b7280")
    out = os.path.join(OUT, filename)
    fig.savefig(out, dpi=160)
    plt.close(fig)
    print("saved", out)


# ============================================================ Gambar 1 & 2
def render_iso(fr):
    p = fr["params"]

    def assembly(ax, extras=True, dz_top=0.0):
        add_bottom_3d(ax, fr)
        add_standoffs_3d(ax, fr, dz=dz_top)
        add_top_3d(ax, fr, alpha=0.75, dz=dz_top)
        if extras:
            add_camera_v2_3d(ax, fr)
            add_battery_v2_3d(ax, fr)
            add_props_v2_3d(ax, fr)

    base = [
        ("Pelat bawah %.1f mm + kantong %.1f mm" % (p["base_t"],
                                                     p["pocket_depth"]), C_BASE),
        ("Guard sisi lengan %.1f x %.1f mm (saluran U)" % (p["wall_t"],
                                                            p["wall_h"]), C_RIB),
        ("Post kamera + backstop 20°", C_BACK),
        ("Stand-off M2 x 25 mm (6x)", C_STANDOFF),
        ("Pelat atas %.1f mm (garpu kamera + slot strap)" % p["top_t"], C_TOP),
    ]
    extras = [("Motor 1404/1504 + prop 3\" (referensi)", C_PROP),
              ("Kamera 19×19 + baterai 3S/4S (referensi)", C_BATT)]

    def f1(ax):
        assembly(ax, extras=True)

    def f2(ax):
        add_bottom_3d(ax, fr)
        add_standoffs_3d(ax, fr)
        add_top_3d(ax, fr, alpha=0.5)
        add_props_v2_3d(ax, fr, alpha=0.18)

    iso(f1, "v2_01_iso_assembly.jpg", 36, -58,
        "F3-V2 — RAKITAN (DUA PELAT + STAND-OFF M2×25)",
        "Wheelbase 150 mm True-X · prop 3\" · ABS cetak · massa cetak "
        f"{fr['mass_total']:.1f} g + stand-off ±2,1 g",
        base + extras, aspect="Tampilan isometrik; elektronik hanya referensi.")

    iso(f2, "v2_02_iso_bawah.jpg", -30, -58,
        "F3-V2 — TAMPAK BAWAH (ALAS CETAK RATA)",
        "Seluruh permukaan z = 0 rata: tanpa support, tanpa brim wajib · "
        "guard sisi menutup tepi lengan",
        base[:3] + [("Guard sisi (dari bawah)", C_RIB)],
        aspect="Pelat atas digambar transparan sebagai referensi.")


# ============================================================ Gambar 3
def render_bottom_dimensions(fr):
    p = fr["params"]
    fig, ax = plt.subplots(figsize=(13.5, 12), dpi=150)
    ax.set_facecolor("#fafbfc")
    # grid
    ax.set_xticks(np.arange(-70, 80, 10))
    ax.set_yticks(np.arange(-70, 80, 10))
    ax.grid(True, color=C_GRID, lw=0.5, alpha=0.7)
    # outline & plate
    draw_geom_2d(ax, fr["bottom_outline"], facecolor="#e3e8ee",
                 edgecolor="#94a3b8", lw=1.2, zorder=2)
    draw_geom_2d(ax, fr["bottom_plate"], facecolor="#c3ccd6",
                 edgecolor="none", zorder=3, alpha=0.9)
    draw_geom_2d(ax, fr["pocket_union"], facecolor=C_POCKET,
                 edgecolor="none", zorder=4, alpha=0.55)
    for w in fr["walls"]:
        draw_geom_2d(ax, w, facecolor=C_RIB, edgecolor="none", zorder=5)
    for post in fr["posts"]:
        draw_geom_2d(ax, post, facecolor=C_POST, edgecolor="none", zorder=5)
    # backstop footprint
    bs = fr["backstop"]
    b = bs["profile_xz"].bounds
    from shapely.geometry import Polygon
    fp = Polygon([(b[0], -7), (b[2], -7), (b[2], 7), (b[0], 7)])
    draw_geom_2d(ax, fp, facecolor=C_BACK, edgecolor="none", zorder=5, alpha=0.85)
    # proyeksi pelat atas (putus-putus)
    draw_geom_2d(ax, fr["top_outline"], facecolor="none", edgecolor="#7b8794",
                 lw=1.0, ls=(0, (5, 4)), zorder=6)
    # prop
    for (mx, my) in fr["motors"]:
        ax.add_patch(Circle((mx, my), p["prop_dia"] / 2, fill=False,
                            ec=C_PROP, lw=1.0, ls=(0, (6, 4)), zorder=6))
        ax.add_patch(Circle((mx, my), 9.2, fill=False, ec=C_MOTOR, lw=1.0,
                            zorder=6))
        for dx in (-4.5, 4.5):
            for dy in (-4.5, 4.5):
                ax.add_patch(Circle((mx + dx, my + dy), 1.2, fc="white",
                                    ec=C_MOTOR, lw=0.8, zorder=7))
    # lubang FC
    for fp_ in p["fc_patterns"]:
        q = fp_ / 2
        for sx in (-1, 1):
            for sy in (-1, 1):
                ax.add_patch(Circle((sx * q, sy * q), 1.2, fc="white",
                                    ec=C_MOTOR, lw=0.8, zorder=7))
    # stand-off
    for (sx, sy) in fr["standoffs"]:
        ax.add_patch(Circle((sx, sy), 1.2, fc="white", ec=C_ACCENT, lw=1.4,
                            zorder=8))
    # slot antena
    for (x0, x1) in [p["ant_x"]]:
        for sgn in (1, -1):
            y0, y1 = sorted(sgn * v for v in p["ant_y"])
            ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fc="white",
                                   ec=C_MOTOR, lw=0.8, zorder=7))
    # slot zip-tie di lengan
    for a in ARM_ANGLES:
        for s_c in p["zip_s"]:
            pts = G2.local_to_global(a, [
                (s_c - p["zip_len"] / 2, -p["zip_w"] / 2),
                (s_c + p["zip_len"] / 2, -p["zip_w"] / 2),
                (s_c + p["zip_len"] / 2, p["zip_w"] / 2),
                (s_c - p["zip_len"] / 2, p["zip_w"] / 2)])
            ax.add_patch(plt.Polygon(pts, fc="white", ec=C_MOTOR, lw=0.7,
                                     zorder=7))
    # jejak kamera
    draw_geom_2d(ax, G2.camera_xy(p), facecolor=C_CAM, edgecolor="none",
                 alpha=0.35, zorder=4)

    # dimensi
    dim_arrow(ax, (53.03, 53.03), (-53.03, -53.03),
              f"Wheelbase {p['wheelbase']:.0f} mm (True-X 45°)",
              text_offset=(-40, -24), fontsize=10)
    dim_arrow(ax, (53.03, 53.03), (-53.03, 53.03),
              f"Jarak pusat motor bersebelahan "
              f"{fr['validation']['adjacent_motor_spacing']:.1f} mm",
              offset=8, text_offset=(0, 5), fontsize=9.5)
    dim_arrow(ax, (-22, -22), (22, -22), "44.0", offset=-7)
    dim_arrow(ax, (-22, -22), (-22, 22), "44.0", offset=-7)
    dim_arrow(ax, (16, 6), (16, -6), "12.0", offset=-4.5, fontsize=8.5)
    leader(ax, (53.03 + 4.5, 53.03 + 4.5), (30, 74),
           "Pola motor 9×9 mm M2 (4 lubang Ø2,4)", fontsize=9)
    leader(ax, (12.75, 12.75), (66, 34),
           "Pola FC 25.5 & 20 mm M2 (Ø2,4)", fontsize=9)
    leader(ax, (30, 10.9), (56, -30),
           "Post kamera (tilt 20°, engsel M2 di z = 17)", fontsize=9)
    leader(ax, (24, 0), (60, 12), "Hidung backstop", fontsize=9)
    leader(ax, (-17, 14), (-68, 44),
           "Stand-off M2×25: (16,±6), (−17,±14), (−18,5,±5), lubang Ø2,4",
           color=C_ACCENT, fontsize=9)
    leader(ax, (-18, 8.9), (-64, 14), "Slot antena (2)", fontsize=9)
    leader(ax, (34, 0.9), (46, -46), "Slot zip-tie kabel (2 per lengan)",
           fontsize=9)
    leader(ax, (fr["pocket_union"].centroid.x, fr["pocket_union"].centroid.y),
           (-64, -44), "Kantong massa 1,4 mm (sisi atas)", fontsize=9)
    leader(ax, (70.6, 4.0), (50, -58),
           f"Pad menunjuk — radius luar {fr['validation']['frame_max_radius']:.1f} mm "
           "(< 113,1 mm cakram prop)", fontsize=9)

    ax.set_xlim(-74, 86)
    ax.set_ylim(-78, 84)
    ax.set_aspect("equal")
    ax.set_title("F3-V2 — PELAT BAWAH (tampak atas, satuan mm)",
                 fontsize=15, fontweight="bold", pad=12)
    ax.set_xlabel("x (mm) → depan")
    fig.text(0.99, 0.01,
             "Oranye = guard sisi · biru = post/backstop · gelap = kantong · "
             "putus-putus = proyeksi pelat atas & cakram prop 3\"",
             ha="right", fontsize=8.5, color="#6b7280")
    plt.tight_layout()
    out = os.path.join(OUT, "v2_03_bottom_dimensions.jpg")
    fig.savefig(out, dpi=150)
    plt.close(fig)
    print("saved", out)


# ============================================================ Gambar 4
def render_top_plate(fr):
    p = fr["params"]
    fig, ax = plt.subplots(figsize=(13.5, 8.6), dpi=150)
    ax.set_facecolor("#fafbfc")
    ax.set_xticks(np.arange(-50, 55, 10))
    ax.set_yticks(np.arange(-20, 25, 5))
    ax.grid(True, color=C_GRID, lw=0.5, alpha=0.7)
    draw_geom_2d(ax, fr["top_outline"], facecolor="#dfe5ec",
                 edgecolor="#94a3b8", lw=1.2, zorder=2)
    draw_geom_2d(ax, fr["top_plate"], facecolor=C_TOP, edgecolor="none",
                 zorder=3, alpha=0.95)
    # jejak baterai
    ax.add_patch(Rectangle((-36, -11.5), 55, 23, fill=False, ec=C_BATT,
                           lw=1.2, ls=(0, (6, 4)), zorder=6))
    # jejak kamera & pelat bawah
    draw_geom_2d(ax, G2.camera_xy(p), facecolor=C_CAM, edgecolor="none",
                 alpha=0.3, zorder=4)
    draw_geom_2d(ax, fr["bottom_outline"], facecolor="none",
                 edgecolor="#7b8794", lw=1.0, ls=(0, (5, 4)), zorder=5)
    for (sx, sy) in fr["standoffs"]:
        ax.add_patch(Circle((sx, sy), 1.2, fc="white", ec=C_ACCENT, lw=1.4,
                            zorder=8))
    # dimensi
    dim_arrow(ax, (-46, -17), (44.5, -17), "90.5", offset=-6)
    dim_arrow(ax, (-46, -17), (-46, 17), "34.0", offset=-7)
    dim_arrow(ax, (20, 10.2), (44.5, 10.2), "24.5", offset=4, fontsize=8.5)
    dim_arrow(ax, (44.5, -10.2), (44.5, 10.2), "20.4 (bukaan garpu)",
              offset=8, fontsize=8.5)
    dim_arrow(ax, (-10.5, 14), (10.5, 14), "21.0", offset=3.5, fontsize=8.5)
    dim_arrow(ax, (10.5, 12.7), (10.5, 15.3), "2.6", offset=3, fontsize=8)
    leader(ax, (0, 14), (-40, 26), "Slot strap baterai 21×2,6 (2)",
           fontsize=9)
    leader(ax, (34, 13.6), (52, 24), "Garpu depan — kamera & lensa lewat di sini",
           fontsize=9)
    leader(ax, (8, 8), (30, -26), "Jendela ringkas (4) — pelat tetap kaku",
           fontsize=9)
    leader(ax, (-18.5, -5), (-46, -25), "Lubang stand-off M2 (6)",
           color=C_ACCENT, fontsize=9)
    leader(ax, (-43, 13), (-52, 22), "Chamfer futuristik", fontsize=9)
    leader(ax, (30, 0), (56, -18),
           "Pelat bawah (proyeksi) — baterai duduk di sini, diikat 2 strap",
           fontsize=9)
    ax.set_xlim(-56, 64)
    ax.set_ylim(-30, 32)
    ax.set_aspect("equal")
    ax.set_title("F3-V2 — PELAT ATAS (tampak atas, satuan mm)",
                 fontsize=15, fontweight="bold", pad=12)
    ax.set_xlabel("x (mm) → depan")
    plt.tight_layout()
    out = os.path.join(OUT, "v2_04_top_plate.jpg")
    fig.savefig(out, dpi=150)
    plt.close(fig)
    print("saved", out)


# ============================================================ Gambar 5
def render_sections(fr):
    import analysis_v2 as A2
    p = fr["params"]
    s_c = 35.0
    sec = A2.section_v2(p, s_c)
    hw = G2.arm_hw(p, s_c)
    t, wt, wh = p["base_t"], p["wall_t"], p["wall_h"]

    fig = plt.figure(figsize=(14.5, 6.2), dpi=150)
    gs = fig.add_gridspec(1, 2, width_ratios=[1.05, 1.35], wspace=0.24)

    # (a) penampang saluran
    ax = fig.add_subplot(gs[0])
    ax.set_facecolor("#fafbfc")
    # pelat
    ax.add_patch(Rectangle((-hw, 0), 2 * hw, t, fc="#c3ccd6", ec="#5c6672",
                           lw=1.2))
    # guard kiri/kanan
    ax.add_patch(Rectangle((hw - wt, t), wt, wh, fc=C_RIB, ec="#b06f00",
                           lw=1.2))
    ax.add_patch(Rectangle((-hw, t), wt, wh, fc=C_RIB, ec="#b06f00",
                           lw=1.2))
    # dimensi
    dim_arrow(ax, (-hw, -1.6), (hw, -1.6), f"w = {2*hw:.1f}", offset=-2.2)
    dim_arrow(ax, (hw + 3.4, 0), (hw + 3.4, t), f"t = {t:.1f}", offset=3.4,
              fontsize=8.5, rotation=90)
    dim_arrow(ax, (hw + 3.4, t), (hw + 3.4, t + wh), f"guard h = {wh:.1f}",
              offset=3.4, fontsize=8.5, rotation=90)
    dim_arrow(ax, (hw - wt, t + wh + 1.6), (hw, t + wh + 1.6),
              f"{wt:.1f}", offset=1.6, fontsize=8.5)
    ax.annotate(f"z̄ = {sec['zbar']:.2f} mm", xy=(0, sec["zbar"]),
                xytext=(-hw - 1, t + wh + 5), fontsize=9, color=C_ACCENT,
                arrowprops=dict(arrowstyle="-", color=C_ACCENT, lw=0.8))
    ax.plot([-hw - 1, hw + 1], [sec["zbar"]] * 2, ls=(0, (4, 3)),
            color=C_ACCENT, lw=1.0)
    ax.text(0, t + wh + 7.5,
            f"A = {sec['A']:.1f} mm²   I = {sec['I']:.1f} mm⁴\n"
            f"Z atas = {sec['Z_top']:.1f}   Z bawah = {sec['Z_bot']:.1f} mm³",
            ha="center", fontsize=10,
            bbox=dict(boxstyle="round,pad=0.35", fc="white", ec="#cbd5e1"))
    ax.set_xlim(-hw - 4, hw + 9)
    ax.set_ylim(-4.5, t + wh + 11)
    ax.set_aspect("equal")
    ax.set_title(f"(a) Penampang lengan B–B pada s = {s_c:.0f} mm "
                 "(saluran U terbalik)", fontsize=11.5, fontweight="bold")
    ax.set_xlabel("v (mm) — melintang lengan")
    ax.set_ylabel("z (mm)")
    ax.grid(True, color=C_GRID, lw=0.5)

    # (b) kurva I(s), Z(s)
    ax = fig.add_subplot(gs[1])
    ax.set_facecolor("#fafbfc")
    ss = np.linspace(fr["s_root"], G2.motor_radius(p), 220)
    Is, Zt, walls = [], [], []
    for s_ in ss:
        sec = A2.section_v2(p, s_)
        Is.append(sec["I"])
        Zt.append(sec["Z_top"])
        walls.append(sec["has_wall"])
    walls = np.array(walls)
    ax.plot(ss, Is, color="#1d3557", lw=2.2, label="I lentur (mm⁴)")
    ax.axhline(19.3, color=C_ACCENT, ls="--", lw=1.4,
               label="pelat datar 2,8 mm saja (≈19 mm⁴)")
    if walls.any():
        ax.axvspan(ss[walls][0], ss[walls][-1], color=C_RIB, alpha=0.15,
                   label="zona guard sisi")
    ax.set_xlabel("s (mm) dari pusat — sepanjang lengan")
    ax.set_ylabel("I (mm⁴)", color="#1d3557")
    ax.tick_params(axis="y", labelcolor="#1d3557")
    ax.grid(True, color=C_GRID, lw=0.5)
    ax.legend(loc="upper right", fontsize=9, framealpha=0.95)

    ax2 = ax.twinx()
    ax2.plot(ss, Zt, color="#e63946", lw=1.8, ls=":", label="Z atas (mm³)")
    ax2.set_ylabel("Z atas (mm³)", color="#e63946")
    ax2.tick_params(axis="y", labelcolor="#e63946")
    ax2.set_ylim(0, max(Zt) * 1.35)
    ax2.legend(loc="center right", fontsize=9, framealpha=0.95)

    for smark, lab in [(fr["s_root"], "akar (tepi badan)"),
                       (p["wall_s0"], "guard mulai"),
                       (G2.motor_radius(p) - 9, "pad mulai")]:
        if ss[0] <= smark <= ss[-1]:
            ax.axvline(smark, color="#94a3b8", lw=0.9, ls=":")
            ax.text(smark, ax.get_ylim()[1] * 0.96, lab, rotation=90,
                    fontsize=7.5, color="#64748b", va="top", ha="right")
    ax.set_title("(b) Distribusi kekakuan lentur sepanjang lengan",
                 fontsize=11.5, fontweight="bold")
    fig.suptitle("F3-V2 — PENAMPANG SALURAN (GUARD SISI) & KEKAKUAN",
                 fontsize=15, fontweight="bold", y=0.99)
    out = os.path.join(OUT, "v2_05_sections.jpg")
    fig.savefig(out, dpi=150, bbox_inches="tight")
    plt.close(fig)
    print("saved", out)


# ============================================================ Gambar 6
def render_exploded(fr):
    p = fr["params"]
    dz_top = 34.0
    fig = plt.figure(figsize=(12.5, 8.6), dpi=160)
    ax = fig.add_axes([0.05, 0.12, 0.9, 0.76], projection="3d")
    ax.set_facecolor("none")
    add_bottom_3d(ax, fr)
    add_standoffs_3d(ax, fr, dz=8.0)
    add_top_3d(ax, fr, alpha=0.9, dz=dz_top)
    add_camera_v2_3d(ax, fr)
    setup3d(ax, elev=32, azim=-62, zmax=70)
    fig.text(0.5, 0.96, "F3-V2 — RAKITAN TERPISAH (EXPLODED)",
             ha="center", va="top", fontsize=17, fontweight="bold",
             color="#111827")
    fig.text(0.5, 0.925,
             "Cetak 2 lembar (pelat bawah menghadap bed, pelat atas terpisah) "
             "→ rakit dengan 6 stand-off M2×25",
             ha="center", va="top", fontsize=10, color="#4b5563")
    # label teks 2D di posisi figure-fraction yang dijamin di dalam kanvas
    # (dengan garis penunjuk ke posisi proyeksi objek)
    labels = [
        (0.055, 0.315, "left",
         "1. Pelat bawah + guard + post + backstop\n"
         f"   t = {p['base_t']:.1f} mm — cetak 1×, alas rata"),
        (0.575, 0.865, "left",
         "3. Pelat atas (garpu kamera, slot strap)\n"
         f"   t = {p['top_t']:.1f} mm — cetak terpisah"),
        (0.715, 0.640, "left",
         "2. 6× stand-off M2×25 mm\n"
         "   jarak pelat 25 mm = ruang kamera 19×19"),
        (0.685, 0.285, "left",
         "Kamera 19×19 tilt 20°\n"
         "   dipegang 2 post integral"),
    ]
    anchors = [(-30, -30, 4), (0, 0, 36), (-17, 14, 16), (29, 0, 17)]
    fig.canvas.draw()
    W, H = fig.canvas.get_width_height()
    for (fx, fy, ha, txt), (ax_, ay_, az_) in zip(labels, anchors):
        M = ax.get_proj()
        v = M @ np.array([ax_, ay_, az_, 1.0])
        fx_a = (v[0] / v[3] + 1.0) / 2.0
        fy_a = (v[1] / v[3] + 1.0) / 2.0
        fig.lines.append(plt.Line2D([fx + 0.145 if fx < 0.5 else fx - 0.005,
                                     fx_a],
                                    [fy + 0.012, fy_a],
                                    transform=fig.transFigure, color="#94a3b8",
                                    lw=0.8, zorder=5))
        fig.text(fx, fy, txt, fontsize=9, color="#1f2933", ha=ha, va="center",
                 zorder=6,
                 bbox=dict(boxstyle="round,pad=0.3", fc="white",
                           ec="#cbd5e1", alpha=0.95))
    lines = [("Pelat bawah (kantong 1,4 mm)", C_BASE),
             ("Guard sisi saluran U", C_RIB),
             ("Post kamera + backstop", C_BACK),
             ("Stand-off M2×25 + mur", C_STANDOFF),
             ("Pelat atas", C_TOP)]
    legend3d(fig, lines)
    out = os.path.join(OUT, "v2_06_exploded.jpg")
    fig.savefig(out, dpi=160)
    plt.close(fig)
    print("saved", out)


# ============================================================ Gambar 7
def render_simulation():
    with open(os.path.join(ROOT, "data", "analysis_v2.json")) as f:
        res = json.load(f)
    fig, axs = plt.subplots(2, 2, figsize=(14.5, 9.6), dpi=150)
    fig.suptitle("F3-V2 — HASIL SIMULASI & SAPUAN UKURAN",
                 fontsize=16, fontweight="bold", y=0.985)
    fig.subplots_adjust(top=0.90, bottom=0.075, hspace=0.42, wspace=0.24,
                        left=0.065, right=0.965)

    # (a) massa
    ax = axs[0, 0]
    vol = res["volume_mm3"]
    keys = [k for k in vol if k != "total"]
    vals = [vol[k] * 1.04e-3 for k in keys]
    labels = ["Pelat bawah", "Guard sisi", "Pelat atas", "Post kamera",
              "Backstop"]
    order = ["pelat_bawah", "guard_sisi", "pelat_atas", "post_kamera",
             "backstop"]
    vals = [vol[k] * 1.04e-3 for k in order]
    cols = [C_BASE, C_RIB, C_TOP, C_POST, C_BACK]
    ax.bar(labels, vals, color=cols, edgecolor="#374151", lw=0.6)
    for i, v in enumerate(vals):
        ax.text(i, v + 0.15, f"{v:.2f} g", ha="center", fontsize=9)
    ax.set_ylabel("massa (g)")
    ax.set_title(f"(a) Komponen massa — cetak {res['mass_total_g']:.2f} g "
                 f"+ stand-off {res['hardware']['mass_est_g']:.1f} g",
                 fontsize=11, fontweight="bold")
    ax.grid(True, axis="y", color=C_GRID, lw=0.5)
    ax.set_ylim(0, max(vals) * 1.25)

    # (b) sweep base_t
    ax = axs[0, 1]
    rows = res["sweeps"]["base_t"]
    x = [r["value"] for r in rows]
    ax.plot(x, [r["sigma_100g"] for r in rows], "o-", color=C_ACCENT,
            lw=2, label="σ impak 100 g (MPa)")
    ax.axhline(15, color="#6b7280", ls="--", lw=1.2, label="batas aman 15 MPa")
    ax.axhline(30, color="#94a3b8", ls=":", lw=1.2, label="yield ABS 30 MPa")
    ax.axvline(p_v := 2.8, color="#1d3557", lw=1.2, ls="-.")
    ax.text(2.82, 8.4, "pilihan 2,8", fontsize=8.5, color="#1d3557")
    ax.set_xlabel("tebal pelat base_t (mm)")
    ax.set_ylabel("σ (MPa)", color=C_ACCENT)
    ax.tick_params(axis="y", labelcolor=C_ACCENT)
    ax.grid(True, color=C_GRID, lw=0.5)
    ax2 = ax.twinx()
    ax2.plot(x, [r["mass_g"] for r in rows], "s-", color="#1d3557", lw=1.8,
             label="massa (g)")
    ax2.plot(x, [r["f_arm_Hz"] for r in rows], "^--", color="#2a9d8f",
             lw=1.5, label="f lentur (Hz)")
    ax2.set_ylabel("massa (g) / frekuensi (Hz)")
    h1, l1 = ax.get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    ax.legend(h1 + h2, l1 + l2, fontsize=8, loc="upper right", ncol=2,
              framealpha=0.95)
    ax.set_title("(b) Sapuan tebal pelat", fontsize=11, fontweight="bold")

    # (c) sweep wall_h
    ax = axs[1, 0]
    rows = res["sweeps"]["wall_h"]
    x = [r["value"] for r in rows]
    ax.plot(x, [r["sigma_100g"] for r in rows], "o-", color=C_ACCENT, lw=2,
            label="σ impak 100 g (MPa)")
    ax.axhline(15, color="#6b7280", ls="--", lw=1.2)
    ax.axvline(6.0, color="#1d3557", lw=1.2, ls="-.")
    ax.text(6.1, 30, "pilihan 6,0", fontsize=8.5, color="#1d3557")
    ax.set_xlabel("tinggi guard wall_h (mm)")
    ax.set_ylabel("σ (MPa)", color=C_ACCENT)
    ax.tick_params(axis="y", labelcolor=C_ACCENT)
    ax.grid(True, color=C_GRID, lw=0.5)
    ax2 = ax.twinx()
    ax2.plot(x, [r["mass_g"] for r in rows], "s-", color="#1d3557", lw=1.8,
             label="massa (g)")
    ax2.plot(x, [r["f_arm_Hz"] for r in rows], "^--", color="#2a9d8f",
             lw=1.5, label="f lentur (Hz)")
    ax2.set_ylabel("massa (g) / frekuensi (Hz)")
    h1, l1 = ax.get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    ax.legend(h1 + h2, l1 + l2, fontsize=8, loc="upper right", ncol=2,
              framealpha=0.95)
    ax.set_title("(c) Sapuan tinggi guard sisi", fontsize=11,
                 fontweight="bold")

    # (d) perbandingan + wheelbase
    ax = axs[1, 1]
    flat = res["flat_plate_ref"]
    cases = res["cases"]
    names = ["Pelat datar\ntanpa guard", "F3-V2\n(guard 6 mm)"]
    sig = [flat["sigma_100g"], cases["impact_100g"]["sigma_top"]]
    frq = [flat["f_arm_Hz"], res["frequency"]["f_arm_Hz"]]
    xx = np.arange(2)
    b = ax.bar(xx - 0.18, sig, width=0.36, color=[C_ACCENT, "#2a9d8f"],
               edgecolor="#374151", lw=0.6, label="σ impak 100 g (MPa)")
    for i, v in enumerate(sig):
        ax.text(i - 0.18, v + 0.8, f"{v:.1f}", ha="center", fontsize=9.5)
    ax.axhline(15, color="#6b7280", ls="--", lw=1.2, label="batas aman 15")
    ax.axhline(30, color="#94a3b8", ls=":", lw=1.2, label="yield 30 MPa")
    ax.set_xticks(xx)
    ax.set_xticklabels(names, fontsize=9.5)
    ax.set_ylabel("σ (MPa)")
    ax.set_ylim(0, 44)
    ax.grid(True, axis="y", color=C_GRID, lw=0.5)
    ax2 = ax.twinx()
    ax2.bar(xx + 0.18, frq, width=0.36, color="#457b9d",
            edgecolor="#374151", lw=0.6, label="f lentur (Hz)")
    for i, v in enumerate(frq):
        ax2.text(i + 0.18, v + 4, f"{v:.0f}", ha="center", fontsize=9.5)
    ax2.set_ylabel("frekuensi (Hz)")
    ax2.set_ylim(0, 240)
    h1, l1 = ax.get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    ax.legend(h1 + h2, l1 + l2, fontsize=8.5, loc="upper left",
              framealpha=0.95)
    ax.set_title("(d) Guard sisi vs pelat datar (massa hampir sama)",
                 fontsize=11, fontweight="bold")

    out = os.path.join(OUT, "v2_07_simulation.jpg")
    fig.savefig(out, dpi=150)
    plt.close(fig)
    print("saved", out)


# ============================================================ Gambar 8
def render_front_side(fr):
    p = fr["params"]
    zt = p["base_t"] + p["standoff_h"]       # 27.8
    ztop = zt + p["top_t"]                    # 29.6
    zprop = p["base_t"] + 13.0                # 15.8

    def height_gauge(ax, x0, ymax):
        ticks = [0, p["base_t"], p["cam_post_h"], zprop, zt, ztop]
        ticks = sorted(set(round(t, 2) for t in ticks if t <= ymax + 0.1))
        ax.plot([x0, x0], [0, ymax], color="#94a3b8", lw=1.0)
        for t in ticks:
            ax.plot([x0 - 1.5, x0 + 1.5], [t, t], color="#94a3b8", lw=1.0)
            ax.text(x0 + 3, t, f"{t:g}", fontsize=7.5, color="#64748b",
                    va="center")
        ax.text(x0 + 3, ymax + 1.6, "z (mm)", fontsize=8, color="#64748b")

    fig, axs = plt.subplots(2, 1, figsize=(14.5, 10.2), dpi=150,
                            gridspec_kw={"height_ratios": [1, 1],
                                         "hspace": 0.32})
    fig.subplots_adjust(top=0.90, bottom=0.05, left=0.055, right=0.975)

    # ---------- TAMPAK DEPAN (proyeksi YZ, sumbu horizontal = y) ----------
    ax = axs[0]
    ax.set_facecolor("#fafbfc")
    ax.set_xticks(np.arange(-70, 80, 10))
    ax.set_yticks(np.arange(-5, 35, 5))
    ax.grid(True, color=C_GRID, lw=0.5)

    def rect(y0, y1, z0, z1, fc, ec="none", a=1.0, z=3):
        ax.add_patch(Rectangle((y0, z0), y1 - y0, z1 - z0, fc=fc, ec=ec,
                               lw=0.8, alpha=a, zorder=z))

    # siluet lengan (proyeksi) + pad + motor
    for my in (53.03, -53.03):
        rect(my - 9.2, my + 9.2, 0, p["base_t"], "#c3ccd6", "#5c6672")
        rect(my - 4.0, my + 4.0, p["base_t"], p["base_t"] + p["wall_h"],
             C_RIB, "#b06f00", a=0.85)
        rect(my - 7.5, my + 7.5, p["base_t"], p["base_t"] + 8.0, C_MOTOR)
        ax.add_patch(Circle((my, zprop), p["prop_dia"] / 2, fill=False,
                            ec=C_PROP, lw=1.2, ls=(0, (6, 4)), zorder=6))
    # badan + lengan (proyeksi y)
    rect(-22, 22, 0, p["base_t"], "#c3ccd6", "#5c6672")
    for sgn in (1, -1):
        rect(sgn * 14, sgn * 50.9, 0, p["base_t"], "#c3ccd6", "#5c6672",
             z=2)
        rect(sgn * 19.8, sgn * 44.7, p["base_t"],
             p["base_t"] + p["wall_h"], C_RIB, "#b06f00", a=0.85, z=3)
    # post kamera
    for sgn in (1, -1):
        rect(sgn * 9.5, sgn * 12.3, 0, p["cam_post_h"], C_POST, "#2b4460")
    # stand-off (proyeksi y)
    for (sx, sy) in fr["standoffs"]:
        rect(sy - 2, sy + 2, p["base_t"], zt, C_STANDOFF, "#6c757d")
        rect(sy - 3.6 / 2, sy + 3.6 / 2, zt - 1.6, zt, "#6c757d")
        rect(sy - 3.6 / 2, sy + 3.6 / 2, zt, zt + 1.6, "#6c757d")
    # pelat atas
    rect(-17, 17, zt, ztop, C_TOP, "#5c6672")
    # kamera + lensa
    corners, lens_c, lens_tip = G2.camera_xz(p)
    zmin = min(z for _, z in corners)
    zmaxc = max(z for _, z in corners)
    rect(-9.5, 9.5, zmin, zmaxc, C_CAM, "#2b2b45", a=0.9, z=5)
    ax.add_patch(Circle((0, lens_c[1]), p["lens_r"], fc="#22222a",
                        ec="none", alpha=0.9, zorder=6))
    # bidang prop
    ax.plot([-66, 66], [zprop, zprop], ls=(0, (7, 4)), color=C_ACCENT,
            lw=1.4, zorder=7)
    ax.text(64, zprop + 1.2, "bidang putar prop (z = 15,8)", fontsize=8.5,
            color=C_ACCENT, ha="right", zorder=7)
    # dimensi
    dim_arrow(ax, (-60.5, -3.5), (60.5, -3.5), "124,5 (lebar total)",
              offset=-4, fontsize=9.5)
    dim_arrow(ax, (-24.5, -1.5), (-24.5, 22), "44", offset=-3, fontsize=8.5)
    dim_arrow(ax, (26, p["base_t"]), (26, zt), "25,0 (stand-off)",
              offset=4, fontsize=9)
    dim_arrow(ax, (-38, ztop), (-38, 0), "29,6", offset=-4, fontsize=8.5)
    leader(ax, (12.3, 14), (34, 24), "Post kamera (2)", fontsize=9)
    leader(ax, (17, 28.7), (40, 33), "Pelat atas — di atas bidang prop",
           fontsize=9)
    leader(ax, (6.5, lens_c[1]), (30, 12), "Lensa 19×19", fontsize=9)
    ax.set_xlim(-72, 74)
    ax.set_ylim(-9, 37)
    ax.set_aspect("equal")
    ax.set_title("(1) TAMPAK DEPAN — proyeksi ke bidang YZ (sumbu horizontal = y)",
                 fontsize=12.5, fontweight="bold")
    ax.set_xlabel("y (mm)")
    ax.set_ylabel("z (mm)")
    height_gauge(ax, 66, 34)

    # ---------- TAMPAK SAMPING (proyeksi XZ) ----------
    ax = axs[1]
    ax.set_facecolor("#fafbfc")
    ax.set_xticks(np.arange(-70, 80, 10))
    ax.set_yticks(np.arange(-5, 35, 5))
    ax.grid(True, color=C_GRID, lw=0.5)

    # siluet pelat bawah (rentang x proyeksi)
    xs_all = np.array(fr["bottom_outline"].exterior.coords)[:, 0]
    rect(xs_all.min(), xs_all.max(), 0, p["base_t"], "#c3ccd6", "#5c6672")
    # guard (rentang x wall)
    wx = []
    for w in fr["walls"]:
        wx.extend(np.array(w.exterior.coords)[:, 0])
    rect(min(wx), max(wx), p["base_t"], p["base_t"] + p["wall_h"], C_RIB,
         "#b06f00", a=0.85)
    # post
    rect(p["cam_post_x0"], p["cam_post_x1"], 0, p["cam_post_h"], C_POST,
         "#2b4460")
    # backstop (profil eksak)
    bs = fr["backstop"]["profile_xz"]
    ax.add_patch(plt.Polygon(list(bs.exterior.coords), fc=C_BACK,
                             ec="#1d4e89", lw=0.8, zorder=4))
    # stand-off
    for (sx, sy) in fr["standoffs"]:
        rect(sx - 2, sx + 2, p["base_t"], zt, C_STANDOFF, "#6c757d")
    # pelat atas (side): solid penuh; garpu ditandai garis putus
    rect(p["top_rear_x"], p["top_front_x"], zt, ztop, C_TOP, "#5c6672")
    ax.plot([p["fork_x0"], p["fork_x0"]], [zt, ztop], ls=(0, (3, 2)),
            color="#fff", lw=1.2, zorder=6)
    # kamera
    ring = corners + [corners[0]]
    ax.add_patch(plt.Polygon(ring, fc=C_CAM, ec="#2b2b45", lw=0.9,
                             alpha=0.9, zorder=5))
    ax.add_patch(Circle(lens_c, p["lens_r"], fc="#22222a", ec="none",
                        alpha=0.9, zorder=6))
    # motor + prop
    for mx in (53.03, -53.03):
        rect(mx - 7.5, mx + 7.5, p["base_t"], p["base_t"] + 8.0, C_MOTOR)
        ax.add_patch(Circle((mx, zprop), p["prop_dia"] / 2, fill=False,
                            ec=C_PROP, lw=1.2, ls=(0, (6, 4)), zorder=6))
    # bidang prop
    ax.plot([-70, 70], [zprop, zprop], ls=(0, (7, 4)), color=C_ACCENT,
            lw=1.4, zorder=7)
    ax.text(68, zprop + 1.2, "bidang putar prop (z = 15,8)", fontsize=8.5,
            color=C_ACCENT, ha="right", zorder=7)
    # dimensi
    dim_arrow(ax, (-75, -3.5), (75, -3.5), "150 (wheelbase diagonal)",
              offset=-4, fontsize=9.5)
    dim_arrow(ax, (p["top_rear_x"], ztop + 2.5), (p["top_front_x"],
                                                  ztop + 2.5),
              "90,5 (pelat atas)", offset=2.5, fontsize=9)
    dim_arrow(ax, (24.5, p["base_t"]), (24.5, zt), "25,0", offset=3.5,
              fontsize=9)
    leader(ax, (lens_tip[0], lens_c[1] + 6.5), (52, 8),
           "Ujung lensa X = 47,3 — di luar pelat atas", fontsize=9)
    leader(ax, (17.5, 19.0), (-60, 33),
           "Backstop miring 20° + gusset (mendukung tilt kamera)", fontsize=9)
    leader(ax, (fr["standoffs"][4][0], 26), (-58, 12),
           "Stand-off M2×25 (3 di sisi ini)", color=C_ACCENT, fontsize=9)
    leader(ax, (0, zt + p["top_t"]), (-20, 34),
           "Pelat atas: kamera & lensa lewat di celah garpu", fontsize=9)
    ax.set_xlim(-78, 78)
    ax.set_ylim(-9, 39)
    ax.set_aspect("equal")
    ax.set_title("(2) TAMPAK SAMPING — proyeksi ke bidang XZ "
                 "(sumbu horizontal = x, → depan)",
                 fontsize=12.5, fontweight="bold")
    ax.set_xlabel("x (mm)")
    ax.set_ylabel("z (mm)")
    height_gauge(ax, 71, 35)

    fig.suptitle("F3-V2 — TAMPAK DEPAN & SAMPING (ELEVASI)",
                 fontsize=16, fontweight="bold", y=0.975)
    out = os.path.join(OUT, "v2_08_front_side.jpg")
    fig.savefig(out, dpi=150)
    plt.close(fig)
    print("saved", out)


# ============================================================ main
def main():
    fr = build_frame_v2()
    render_iso(fr)
    render_bottom_dimensions(fr)
    render_top_plate(fr)
    render_sections(fr)
    render_exploded(fr)
    render_simulation()
    render_front_side(fr)


if __name__ == "__main__":
    main()
