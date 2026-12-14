#!/usr/bin/env python3
"""F3-V2 — varian futuristik dua pelat (bottom plate + top plate) + stand-off M2x25 mm.

Perbedaan utama dengan F3-ABS (satu lembar):
  * Pelat bawah (2.8 mm): badan + lengan bersisi sudut (profil fasat) + pad motor
    menunjuk + tab kamera + hidung backstop.
  * Guard sisi (dinding U) sepanjang lengan: 2 dinding 2.8 x 6.0 mm -> penampang
    saluran (channel) yang jauh lebih kaku dari pelat datar, sekaligus "guard" sisi.
  * Pelat atas (2.0 mm): strip panjang dengan garpu depan (fork) untuk kamera,
    slot strap baterai, jendela ringkas, 6 lubang stand-off.
  * 6x stand-off M2 x 25 mm (jarak pelat bawah-atas = 25 mm).
  * Kamera micro 19x19 tilt 20deg DI ANTARA pelat (post integral di pelat bawah).
  * Baterai di ATAS pelat atas (2 slot strap).
"""
import math

from shapely.geometry import Polygon, box, Point
from shapely.ops import unary_union
from shapely.affinity import rotate

RHO_ABS = 1.04e-3  # g/mm^3
ARM_ANGLES = [45.0, 135.0, 225.0, 315.0]


# ----------------------------------------------------------------------------- params
def default_params_v2() -> dict:
    return {
        # ---- layout ----
        "wheelbase": 150.0,          # diagonal motor-motor (True-X 45 derajat)
        "prop_dia": 76.2,            # 3 inci
        # ---- pelat bawah ----
        "base_t": 2.8,
        "body_size": 44.0,
        "body_chamfer": 7.0,         # oktagon futuristik (fasat sudut)
        # profil lengan bersisi sudut: (s dari pusat, setengah lebar)
        "arm_profile": [(10.0, 6.75), (14.0, 6.75), (17.0, 5.4),
                        (46.0, 5.0), (50.0, 4.1), (68.0, 4.0)],
        # ---- guard sisi (dinding saluran) ----
        "wall_t": 2.8,
        "wall_h": 6.0,
        "wall_s0": 25.5,             # mulai dari tepi badan (x+y=37 -> s=26.16)
        "wall_s1": 59.0,             # berhenti sebelum pad motor
        "wall_tip": 1.2,             # lebar ujung dinding (chamfer 3 mm)
        "wall_chamfer": 3.0,
        # ---- pad motor menunjuk ----
        "pad_nose": 10.5,            # tonjolan hidung di depan motor
        "pad_hw": 9.2,               # setengah lebar maksimum pad
        # ---- lubang ----
        "motor_patterns": [9.0],
        "motor_hole": 2.4,
        "fc_patterns": [20.0, 25.5],
        "fc_hole": 2.4,
        # ---- stand-off M2 x 25 mm ----
        "standoff_h": 25.0,
        "standoff_hole": 2.4,
        "standoff_r_body": 2.0,      # luar badan stand-off (M2 kepala/nut ~3.8)
        "standoffs": [(16.0, 6.0), (16.0, -6.0),
                      (-17.0, 14.0), (-17.0, -14.0),
                      (-18.5, 5.0), (-18.5, -5.0)],
        # ---- pelat atas ----
        "top_t": 1.8,
        "top_half_w": 17.0,
        "top_rear_x": -46.0,
        "top_front_x": 44.5,
        "fork_x0": 20.0,             # awal garpu (bukaan depan)
        "fork_inner": 10.2,          # tepi dalam garpu ( |y| )
        "fork_facet": 4.0,           # fasat dasar garpu (20 -> 24)
        "strap_x": 10.5,             # slot strap: x -+10.5
        "strap_w": 2.6,
        "strap_y": 14.0,             # pusat slot strap (y -+14)
        "window": {"front_x": (3.0, 13.0), "rear_x": (-13.0, -5.0),
                   "y": (5.0, 11.0)},
        # ---- kamera (identik F3-ABS) ----
        "cam_gap": 19.0,
        "cam_post_t": 2.8,
        "cam_post_x0": 22.0,
        "cam_post_x1": 34.5,
        "cam_post_h": 20.5,
        "cam_pivot_x": 29.0,
        "cam_pivot_z": 17.0,
        "cam_hole_d": 2.4,
        "cam_tilt_deg": 20.0,
        "cam_half": 9.5,
        "lens_protrusion": 10.0,
        "lens_r": 6.5,
        # ---- backstop (memakai backstop_geometry() F3-ABS) ----
        "backstop_t": 2.4,
        "backstop_w": 14.0,
        "backstop_top_margin": 0.8,
        "backstop_gusset_w": 5.0,
        "backstop_gusset_h": 7.0,
        "center_t": 2.8,             # z dasar backstop = atas pelat bawah
        # ---- slot lain ----
        "zip_s": [34.0, 44.0],       # slot zip-tie di lengan (di antara dinding)
        "zip_len": 4.5,
        "zip_w": 1.8,
        "ant_x": (-20.0, -16.0),     # slot antena di badan belakang
        "ant_y": (8.0, 9.8),
        # ---- kantong massa ----
        "pocket_wall": 2.5,
        "pocket_depth": 1.4,
        "pocket_hole_margin": 2.0,
        "pocket_wall_margin": 1.2,   # jarak kantong ke guard sisi
        "pocket_post_margin": 1.5,
    }


# ------------------------------------------------------------------ geometri 2D
def local_to_global(angle_deg, pts):
    a = math.radians(angle_deg)
    c, s = math.cos(a), math.sin(a)
    return [(x * c - y * s, x * s + y * c) for x, y in pts]


def arm_hw(p: dict, s: float) -> float:
    """Setengah lebar lengan pada jarak s (interpolasi profil fasat)."""
    prof = p["arm_profile"]
    if s <= prof[0][0]:
        return prof[0][1]
    for (s0, w0), (s1, w1) in zip(prof, prof[1:]):
        if s <= s1:
            t = (s - s0) / (s1 - s0)
            return w0 + t * (w1 - w0)
    return prof[-1][1]


def motor_radius(p: dict) -> float:
    return p["wheelbase"] / 2.0


def arm_polygon(p: dict, angle_deg: float) -> Polygon:
    prof = list(p["arm_profile"])
    prof[-1] = (motor_radius(p) - 7.0, prof[-1][1])  # selalu tumpang pad
    left = [(s, w) for s, w in prof]
    right = [(s, -w) for s, w in reversed(prof)]
    return Polygon(local_to_global(angle_deg, left + right))


def pad_polygon(p: dict, angle_deg: float) -> Polygon:
    """Pad motor bersisi sudut (hidung menunjuk ke depan, ekor mengecil)."""
    hw, nose = p["pad_hw"], p["pad_nose"]
    cx = motor_radius(p)
    rear = cx - 9.0
    local = [(cx + nose, 0.0),
             (cx + 5.0, hw * 0.78),
             (cx - 3.5, hw),
             (rear, hw * 0.58),
             (rear, -hw * 0.58),
             (cx - 3.5, -hw),
             (cx + 5.0, -hw * 0.78)]
    return Polygon(local_to_global(angle_deg, local))


def body_polygon(p: dict) -> Polygon:
    h = p["body_size"] / 2.0
    c = p["body_chamfer"]
    return Polygon([(-h + c, -h), (h - c, -h), (h, -h + c), (h, h - c),
                    (h - c, h), (-h + c, h), (-h, h - c), (-h, -h + c)])


def circle(x, y, r) -> Polygon:
    return Point(x, y).buffer(r, quad_segs=24)


def wall_band(p: dict, angle_deg: float, side: float = +1) -> Polygon:
    """Footprint guard sisi (pita tepi lengan) dengan ujung chamfer.

    side = +1 -> tepi v>0, side = -1 -> tepi v<0.
    """
    s0 = p["wall_s0"]
    s1 = min(p["wall_s1"], motor_radius(p) - 16.0)
    tw, tip, ch = p["wall_t"], p["wall_tip"], p["wall_chamfer"]
    n = 14
    outer, inner = [], []
    for i in range(n + 1):
        s = s0 + (s1 - s0) * i / n
        w_out = arm_hw(p, s)
        # lebar pita: penuh tw, menyempit ke tip di 3 mm terakhir
        if s <= s1 - ch:
            band = tw
        else:
            band = tw + (tip - tw) * (s - (s1 - ch)) / ch
        outer.append((s, side * w_out))
        inner.append((s, side * (w_out - band)))
    pts = outer + list(reversed(inner))
    return Polygon(local_to_global(angle_deg, pts)).buffer(0)


def rounded_rect(x0, y0, x1, y1, r) -> Polygon:
    return box(x0, y0, x1, y1).buffer(-r, quad_segs=8).buffer(r, quad_segs=8)


def post_polygon(p: dict, side: float) -> Polygon:
    """Post kamera (side = +1 y>0 / -1 y<0), di luar badan kamera."""
    y0 = p["cam_gap"] / 2.0
    y1 = y0 + p["cam_post_t"]
    if side > 0:
        return rounded_rect(p["cam_post_x0"], y0, p["cam_post_x1"], y1, 1.3)
    return rounded_rect(p["cam_post_x0"], -y1, p["cam_post_x1"], -y0, 1.3)


def nose_tab(p: dict) -> Polygon:
    """Tab hidung di bawah backstop (pelat bawah menonjol ke depan)."""
    h = p["body_size"] / 2.0
    return Polygon([(h, -7.6), (h + 2.9, -7.6), (h + 2.9, 7.6), (h, 7.6)])


def top_plate_outline(p: dict) -> Polygon:
    hw = p["top_half_w"]
    xr, xf = p["top_rear_x"], p["top_front_x"]
    fx0, fi, ff = p["fork_x0"], p["fork_inner"], p["fork_facet"]
    ch = 6.0  # chamfer belakang
    return Polygon([
        (xr + ch, hw), (fx0, hw), (xf - 3.5, hw), (xf, hw - 3.5),
        (xf, fi), (fx0 + ff, fi), (fx0, fi + ff),
        (fx0, -(fi + ff)), (fx0 + ff, -fi), (xf, -fi),
        (xf, -(hw - 3.5)), (xf - 3.5, -hw), (xr + ch, -hw),
        (xr, -(hw - ch)), (xr, hw - ch),
    ])


def _rot_slot(p: dict, angle_deg: float, s_c: float) -> Polygon:
    pts = [(s_c - p["zip_len"] / 2, -p["zip_w"] / 2),
           (s_c + p["zip_len"] / 2, -p["zip_w"] / 2),
           (s_c + p["zip_len"] / 2, p["zip_w"] / 2),
           (s_c - p["zip_len"] / 2, p["zip_w"] / 2)]
    return Polygon(local_to_global(angle_deg, pts))


# ------------------------------------------------------------------- kamera
def camera_xz(p: dict):
    """Sudut-sudut kamera (x, z) setelah tilt + lingkaran lensa (pusat, r)."""
    th = math.radians(p["cam_tilt_deg"])
    c, s = math.cos(th), math.sin(th)
    h = p["cam_half"]
    corners = []
    for u, w in [(h, h), (-h, h), (-h, -h), (h, -h)]:
        corners.append((p["cam_pivot_x"] + u * c - w * s,
                        p["cam_pivot_z"] + u * s + w * c))
    lens_c = (p["cam_pivot_x"] + (h + p["lens_protrusion"] / 2) * c,
              p["cam_pivot_z"] + (h + p["lens_protrusion"] / 2) * s)
    lens_tip = (p["cam_pivot_x"] + (h + p["lens_protrusion"]) * c,
                p["cam_pivot_z"] + (h + p["lens_protrusion"]) * s)
    return corners, lens_c, lens_tip


def camera_xy(p: dict) -> Polygon:
    """Jejak kamera + lensa di tampak atas (untuk validasi jarak ke prop)."""
    th = math.radians(p["cam_tilt_deg"])
    c, s = math.cos(th), math.sin(th)
    h = p["cam_half"]
    dx = h * c + h * s  # rentang x kamera miring
    body = box(p["cam_pivot_x"] - dx, -h, p["cam_pivot_x"] + dx, h)
    lens = circle(p["cam_pivot_x"] + h + p["lens_protrusion"] / 2, 0,
                  p["lens_r"])
    return unary_union([body, lens])


# --------------------------------------------------------------------- build
def motor_positions(p: dict):
    r = p["wheelbase"] / 2.0
    d = r / math.sqrt(2.0)
    return [(d, d), (-d, d), (-d, -d), (d, -d)]


def build_frame_v2(params: dict | None = None) -> dict:
    p = default_params_v2() if params is None else params
    hw_body = p["body_size"] / 2.0

    # --- garis besar pelat bawah ---
    body = body_polygon(p)
    nose = nose_tab(p)
    posts = [post_polygon(p, +1), post_polygon(p, -1)]
    arms = [arm_polygon(p, a) for a in ARM_ANGLES]
    pads = [pad_polygon(p, a) for a in ARM_ANGLES]
    outline = unary_union([body, nose] + posts + arms + pads)

    # --- lubang pelat bawah ---
    holes = []
    mp = motor_positions(p)
    pat = p["motor_patterns"][0] / 2.0
    for (mx, my) in mp:
        for dx in (-pat, pat):
            for dy in (-pat, pat):
                holes.append(circle(mx + dx, my + dy, p["motor_hole"] / 2))
    for fp in p["fc_patterns"]:
        q = fp / 2.0
        for sx in (-1, 1):
            for sy in (-1, 1):
                holes.append(circle(sx * q, sy * q, p["fc_hole"] / 2))
    for (sx, sy) in p["standoffs"]:
        holes.append(circle(sx, sy, p["standoff_hole"] / 2))
    ax0, ax1 = p["ant_x"]
    ay0, ay1 = p["ant_y"]
    holes += [box(ax0, ay0, ax1, ay1), box(ax0, -ay1, ax1, -ay0)]
    for a in ARM_ANGLES:
        for s_c in p["zip_s"]:
            holes.append(_rot_slot(p, a, s_c))

    bottom_plate = outline.difference(unary_union(holes))

    # --- guard sisi (dinding saluran, dua sisi tiap lengan) ---
    walls = [wall_band(p, a, side)
             for a in ARM_ANGLES for side in (+1, -1)]

    # --- backstop (reuse F3-ABS) ---
    import geometry as G1
    bs = G1.backstop_geometry(p)

    # --- pelat atas ---
    top_outline = top_plate_outline(p)
    top_holes = [circle(sx, sy, p["standoff_hole"] / 2)
                 for (sx, sy) in p["standoffs"]]
    sx, sw, sy = p["strap_x"], p["strap_w"], p["strap_y"]
    top_holes += [box(-sx, sy - sw / 2, sx, sy + sw / 2),
                  box(-sx, -sy - sw / 2, sx, -sy + sw / 2)]
    win = p["window"]
    for (x0, x1) in (win["front_x"], win["rear_x"]):
        y0, y1 = win["y"]
        tr = Polygon([(x0, y0), (x1, y0 + 1.2), (x1, y1 - 1.2), (x0 + 1.2, y1)])
        top_holes += [tr, rotate(tr, 180, origin=(0, 0))]
    top_plate = top_outline.difference(unary_union(top_holes))

    # --- kantong massa di pelat bawah (sisi atas) ---
    wall_u = unary_union(walls)
    pocket = outline.buffer(-p["pocket_wall"]).difference(
        unary_union([h.buffer(p["pocket_hole_margin"]) for h in holes] +
                    [wall_u.buffer(p["pocket_wall_margin"])] +
                    [q.buffer(p["pocket_post_margin"]) for q in posts] +
                    [nose.buffer(p["pocket_wall"])]))
    pocket = pocket.buffer(-1.0).buffer(1.0)  # haluskan
    pocket = pocket.intersection(body.buffer(-p["pocket_wall"]))
    pocket = pocket.difference(unary_union(
        [h.buffer(p["pocket_hole_margin"]) for h in holes] +
        [wall_u.buffer(p["pocket_wall_margin"])]))

    # --- volume & massa ---
    v_plate = bottom_plate.area * p["base_t"]
    v_posts = sum(q.area for q in posts) * (p["cam_post_h"] - p["base_t"])
    v_walls = sum(q.area for q in walls) * p["wall_h"]
    v_back = bs["volume"]
    v_top = top_plate.area * p["top_t"]
    v_total = v_plate + v_posts + v_walls + v_back + v_top

    # --- akar balok: tepi fasat sudut badan (garis x+y = h + (h - c)) ---
    edge = hw_body + (hw_body - p["body_chamfer"])          # = 37 mm
    s_root = edge / math.sqrt(2.0)                           # = 26.16 mm

    # --- validasi ---
    prop_r = p["prop_dia"] / 2.0
    motors = motor_positions(p)
    m_r = p["wheelbase"] / 2.0
    adj = m_r * math.sqrt(2.0)
    # radius maks frame
    max_r = 0.0
    for geom in [outline, top_outline]:
        xs, ys = geom.exterior.coords.xy
        max_r = max(max_r, max(math.hypot(x, y) for x, y in zip(xs, ys)))
    # jarak bilah ke badan tengah (body+nose+posts)
    core = unary_union([body, nose])
    clr_body = min(circle(mx, my, prop_r).distance(core)
                   for mx, my in motors)
    # jarak bilah ke rakitan kamera (post + kamera + lensa)
    cam = unary_union([posts[0], posts[1], camera_xy(p)])
    clr_cam = min(circle(mx, my, prop_r).distance(cam) for mx, my in motors)
    # stand-off vs prop
    clr_st = min(math.hypot(sx - mx, sy - my) - prop_r - p["standoff_r_body"]
                 for (sx, sy) in p["standoffs"] for mx, my in motors)
    # kamera vs pelat atas
    corners, lens_c, lens_tip = camera_xz(p)
    z_top = p["base_t"] + p["standoff_h"]
    # sampel tepi kamera (x,z) pada wilayah pelat padat (x <= fork_x0)
    cam_solid = []
    ring = corners + [corners[0]]
    for (x0, z0), (x1, z1) in zip(ring, ring[1:]):
        for i in range(41):
            t = i / 40
            x, z = x0 + t * (x1 - x0), z0 + t * (z1 - z0)
            if x <= p["fork_x0"]:
                cam_solid.append(z)
    clr_cam_top = min([z_top - max(cam_solid)] +
                      [z_top - lens_c[1] - p["lens_r"]])
    fork_gap = p["fork_inner"] - p["cam_half"]
    lens_beyond = lens_tip[0] - p["top_front_x"]
    bs_ztop = p["cam_pivot_z"] + p["cam_half"] * math.cos(
        math.radians(p["cam_tilt_deg"])) + p["backstop_top_margin"]

    return {
        "params": p,
        "motors": motors,
        "bottom_outline": outline,
        "bottom_plate": bottom_plate,
        "holes": holes,
        "posts": posts,
        "walls": walls,
        "backstop": bs,
        "top_outline": top_outline,
        "top_plate": top_plate,
        "standoffs": p["standoffs"],
        "pocket_union": pocket,
        "pocket_depth": p["pocket_depth"],
        "volume": {"pelat_bawah": v_plate, "post_kamera": v_posts,
                   "guard_sisi": v_walls, "backstop": v_back,
                   "pelat_atas": v_top, "total": v_total},
        "mass_total": v_total * RHO_ABS,
        "s_root": s_root,
        "L_arm": m_r - s_root,
        "validation": {
            "wheelbase": p["wheelbase"],
            "adjacent_motor_spacing": adj,
            "prop_tip_gap_adjacent_mm": adj - p["prop_dia"],
            "prop_tip_radius": m_r + prop_r,
            "frame_max_radius": max_r,
            "frame_inside_prop_disc": max_r < m_r + prop_r,
            "clearance_prop_to_core_mm": clr_body,
            "clearance_prop_to_camera_assembly_mm": clr_cam,
            "clearance_prop_to_standoffs_mm": clr_st,
            "z_prop_plane_above_bed_mm": p["base_t"] + 13.0,
            "z_top_plate_above_bed_mm": z_top,
            "top_plate_above_prop_plane_mm": z_top - (p["base_t"] + 13.0),
            "clearance_backstop_to_top_plate_mm": z_top - bs_ztop,
            "clearance_post_to_top_plate_mm": z_top - p["cam_post_h"],
            "camera_max_z_under_solid_plate": max(cam_solid),
            "clearance_camera_to_top_plate_solid_mm": z_top - max(cam_solid),
            "fork_lateral_gap_to_camera_mm": fork_gap,
            "lens_tip_beyond_fork_mm": lens_beyond,
            "camera_min_z_mm": min(z for _, z in corners),
            "camera_max_z_mm": max(z for _, z in corners),
            "lens_tip_x_mm": lens_tip[0],
        },
    }


if __name__ == "__main__":
    fr = build_frame_v2()
    v = fr["volume"]
    print(f"Massa total F3-V2 = {fr['mass_total']:.2f} g  "
          f"(volume {v['total']:.0f} mm^3)")
    for k, val in v.items():
        if k != "total":
            print(f"  {k:14s} {val:8.0f} mm^3  {val*RHO_ABS:6.2f} g")
    print(f"s_root = {fr['s_root']:.2f} mm, L = {fr['L_arm']:.2f} mm")
    print(f"pelat bawah area = {fr['bottom_plate'].area:.0f} mm^2, "
          f"pelat atas area = {fr['top_plate'].area:.0f} mm^2, "
          f"kantong = {fr['pocket_union'].area:.0f} mm^2")
    for k, val in fr["validation"].items():
        print(f"  {k}: {val}")
