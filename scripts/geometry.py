"""
Geometri parametrik frame drone 3 inci "F3-ABS" (True-X, cetak 1 lembar, lorong cetak di lantai).

Semua satuan milimeter (mm), massa gram (g).
Sumbu: x = depan (nose), y = kiri, z = atas (keluar dari bed cetak; z=0 = permukaan bed).

Fungsi utama:
    build_frame(params) -> dict berisi layer 2D (shapely) + volume + massa + validasi
    section_properties(params, s) -> properti penampang balok lengan pada posisi s
"""
from __future__ import annotations

import math

from shapely.geometry import Polygon, Point, box
from shapely.ops import unary_union

RHO_ABS = 1.04e-3  # g/mm^3 (ABS cetak, 100% infill)

ARM_ANGLES = [45.0, 135.0, 225.0, 315.0]


# --------------------------------------------------------------------------------------
# Parameter desain (default = hasil optimasi, lihat scripts/analysis.py)
# --------------------------------------------------------------------------------------
def default_params() -> dict:
    return {
        # --- layout ---
        "wheelbase": 150.0,          # diagonal motor-ke-motor (mm), True-X
        "prop_dia": 76.2,            # baling-baling 3 inci
        # --- pelat dasar ---
        "base_t": 2.8,               # tebal pelat lengan / pad (mm)
        # --- badan tengah ---
        "center_size": 44.0,
        "center_r": 7.0,
        "center_t": 4.0,             # tebal total pelat tengah (z 0..4.0)
        "boss_size": 31.0,           # cincin boss FC di atas pelat tengah (z base_t..center_t)
        "boss_r": 2.0,
        "boss_hole": 17.0,           # rongga tengah cincin boss (meringankan, baterai tetap duduk di cincin)
        "boss_hole_r": 1.5,
        # --- lengan ---
        "arm_s0": 10.0,              # awal trapesium lengan (di dalam badan)
        "arm_s1": 67.0,              # ujung lengan (masuk ke pad motor)
        "arm_root_w": 13.5,          # lebar lengan di s0
        "arm_tip_w": 9.4,            # lebar lengan di s1
        # --- rusuk (rib) T-beam di atas lengan ---
        "rib_b": 3.6,                # lebar rusuk
        "rib_h": 6.0,                # tinggi rusuk di atas pelat dasar
        "rib_s0": 25.5,              # mulai di dalam sisi badan (menyatu)
        "rib_s1": 63.0,              # berhenti sebelum pad motor
        "rib_chamfer": 3.0,
        "rib_tip_hw": 0.6,
        # --- pad motor ---
        "pad_r": 9.2,
        "motor_patterns": [9.0],     # pola lubang motor (9x9 standar 1404/1504; opsional [9,12])
        "motor_hole": 2.4,
        # --- lubang FC ---
        "fc_patterns": [20.0, 25.5], # 20x20 & 25.5x25.5, baut M2
        "fc_hole": 2.4,
        # --- slot strap baterai ---
        "strap_x_len": 22.0,
        "strap_w": 2.6,
        "strap_y": 17.5,
        # --- kantong pengurang massa (pocket) otomatis di pelat dasar ---
        "pocket_wall": 2.5,          # lebar dinding tepi yang dipertahankan (mm)
        "pocket_depth": 1.4,         # kedalaman kantong dari permukaan atas pelat (1 lapis 1.4 mm)
        "pocket_hole_margin": 2.0,   # jarak kantong ke tepi lubang/slot (mm)
        "pocket_rib_margin": 1.2,    # jarak kantong ke proyeksi rusuk (mm)
        "pocket_pad_clear": 0.0,     # pad motor dipertahankan penuh (0 = penuh)
        # --- slot zip-tie di lengan & kabel antena ---
        "zip_s": [54.0, 60.0],
        "zip_len": 4.5,
        "zip_w": 1.8,
        "ant_x": [-20.0, -16.0],
        "ant_y": [-5.0, 5.0],
        "ant_w": 1.8,
        # --- pod kamera micro 19x19 ---
        "cam_gap": 19.0,             # jarak dalam antar post (lebar kamera)
        "cam_post_t": 2.8,           # tebal post (sumbu y)
        "cam_post_x0": 22.0,         # menempel sisi depan blok tengah (x = center_size/2)
        "cam_post_x1": 34.5,
        "cam_post_h": 20.5,
        "cam_pivot_x": 29.0,         # sumbu engsel kamera (lubang M2 di post)
        "cam_pivot_z": 17.0,
        "cam_hole_d": 2.4,
        "cam_tilt_deg": 20.0,
        "cam_half": 9.5,             # setengah tinggi/panjang kamera 19x19
        "backstop_t": 2.4,
        "backstop_w": 14.0,
        "backstop_top_margin": 0.8,
        "backstop_gusset_w": 5.0,
        "backstop_gusset_h": 7.0,
        "lens_protrusion": 10.0,     # tonjolan lensa di depan muka kamera (cek jarak prop)
        "lens_r": 6.5,
    }


# --------------------------------------------------------------------------------------
# Helper geometri 2D
# --------------------------------------------------------------------------------------
def rounded_square(size: float, r: float) -> Polygon:
    h = size / 2.0
    return box(-h, -h, h, h).buffer(-r).buffer(r, quad_segs=12)


def arm_frame(angle_deg: float):
    a = math.radians(angle_deg)
    ca, sa = math.cos(a), math.sin(a)

    def to_global(s, v):
        return (s * ca - v * sa, s * sa + v * ca)

    return to_global, a


def arm_polygon(params: dict, angle_deg: float) -> Polygon:
    p = params
    tg, _ = arm_frame(angle_deg)
    s0, s1 = p["arm_s0"], p["arm_s1"]
    hw0, hw1 = p["arm_root_w"] / 2.0, p["arm_tip_w"] / 2.0
    return Polygon([tg(s0, -hw0), tg(s1, -hw1), tg(s1, hw1), tg(s0, hw0)])


def arm_halfwidth(params: dict, s: float) -> float:
    p = params
    s0, s1 = p["arm_s0"], p["arm_s1"]
    hw0, hw1 = p["arm_root_w"] / 2.0, p["arm_tip_w"] / 2.0
    t = (s - s0) / (s1 - s0)
    return hw0 + (hw1 - hw0) * t


def rib_polygon(params: dict, angle_deg: float) -> Polygon:
    p = params
    tg, _ = arm_frame(angle_deg)
    s0, s1, hw = p["rib_s0"], p["rib_s1"], p["rib_b"] / 2.0
    c, tip = p["rib_chamfer"], p["rib_tip_hw"]
    loc = [(s0, -tip), (s0 + c, -hw), (s1 - c, -hw), (s1, -tip),
           (s1, tip), (s1 - c, hw), (s0 + c, hw), (s0, tip)]
    return Polygon([tg(s, v) for s, v in loc])


def local_rect(params: dict, angle_deg: float, s_c: float, length: float, width: float) -> Polygon:
    tg, _ = arm_frame(angle_deg)
    return Polygon([tg(s_c - length / 2, -width / 2), tg(s_c + length / 2, -width / 2),
                    tg(s_c + length / 2, width / 2), tg(s_c - length / 2, width / 2)])


def circle(x: float, y: float, r: float) -> Polygon:
    return Point(x, y).buffer(r, quad_segs=14)


def motor_patterns(params: dict):
    return list(params.get("motor_patterns", [9.0]))


def pad_radius(params: dict) -> float:
    """Radius pad = cukup untuk pola baut terbesar + margin 2 mm, minimal pad_r."""
    pats = motor_patterns(params)
    r = max(pats) / 2.0 * math.sqrt(2.0) + 2.0
    return max(params["pad_r"], r)


def motor_positions(params: dict):
    """True-X: motor di 45/135/225/315 derajat.
    wheelbase = jarak diagonal motor-ke-motor; radius motor dari pusat = wheelbase/2,
    koordinat motor = radius/sqrt2 pada sumbu x dan y."""
    r = params["wheelbase"] / 2.0
    q = r / math.sqrt(2.0)
    return [(q, q), (-q, q), (-q, -q), (q, -q)], r


def center_ray_exit(params: dict, angle_deg: float) -> float:
    """Jarak dari pusat ke tepi badan tengah sepanjang sinar."""
    center = rounded_square(params["center_size"], params["center_r"])
    a = math.radians(angle_deg)
    s_lo, s_hi = 0.0, 200.0
    for _ in range(80):
        mid = 0.5 * (s_lo + s_hi)
        if center.contains(Point(mid * math.cos(a), mid * math.sin(a))):
            s_lo = mid
        else:
            s_hi = mid
    return s_lo


# --------------------------------------------------------------------------------------
# Modul kamera (backstop + gusset) dihitung di bidang XZ
# --------------------------------------------------------------------------------------
def backstop_geometry(params: dict) -> dict:
    """
    Dinding sandaran belakang kamera:
      - pelat miring setebal t dengan muka depan tegak lurus sumbu kamera (tilt 20° dari vertikal)
      - gusset segitiga di belakang pelat bagian bawah
      - berdiri di atas platform badan tengah (z = center_t)
    """
    p = params
    th = math.radians(p["cam_tilt_deg"])
    c, s = math.cos(th), math.sin(th)
    xp, zp, h = p["cam_pivot_x"], p["cam_pivot_z"], p["cam_half"]
    # titik tengah sisi belakang kamera (lokal dx=-h, dz=0) setelah rotasi hidung-naik th
    x_back = xp - h * c
    z_back = zp - h * s
    tan = math.tan(th)

    def face_x(z):
        return x_back - (z - z_back) * tan

    z_bot = p["center_t"]
    z_top = zp + h * c + p["backstop_top_margin"]   # puncak sisi belakang kamera + margin
    t = p["backstop_t"]
    nx, nz = -c, -s                                  # normal pelat menjauhi kamera

    # pelat (poligon XZ)
    xb_b, xb_t = face_x(z_bot), face_x(z_top)
    plate = Polygon([
        (xb_b, z_bot), (xb_t, z_top),
        (xb_t + nx * t, z_top + nz * t), (xb_b + nx * t, z_bot + nz * t),
    ])
    # gusset segitiga
    zg = z_bot + p["backstop_gusset_h"]
    gusset = Polygon([
        (xb_b, z_bot),
        (xb_b + nx * t - p["backstop_gusset_w"], z_bot),
        (face_x(zg) + nx * t, zg + nz * t),
    ])
    prof = unary_union([plate, gusset])
    area = prof.area
    w = p["backstop_w"]
    return {
        "profile_xz": prof, "plate_xz": plate, "gusset_xz": gusset,
        "face_x": face_x, "width": w, "t": t,
        "z_bot": z_bot, "z_top": z_top,
        "x_back": x_back, "z_back": z_back,
        "plate_length": (z_top - z_bot) / c,
        "volume": area * w,
        "tilt_deg": p["cam_tilt_deg"],
    }


# --------------------------------------------------------------------------------------
# Build frame
# --------------------------------------------------------------------------------------
def build_frame(params: dict | None = None) -> dict:
    p = default_params() if params is None else params
    base_t = p["base_t"]
    center_t = p["center_t"]
    rib_top = base_t + p["rib_h"]

    center = rounded_square(p["center_size"], p["center_r"])
    boss = rounded_square(p["boss_size"], p["boss_r"]).difference(
        rounded_square(p["boss_hole"], p["boss_hole_r"]))
    motors, motor_r = motor_positions(p)
    pad_r = pad_radius(p)
    arms = [arm_polygon(p, a) for a in ARM_ANGLES]
    pads = [circle(x, y, pad_r) for x, y in motors]
    ribs = [rib_polygon(p, a) for a in ARM_ANGLES]

    # ---- lubang & slot ----
    motor_holes = []
    for mx, my in motors:
        for pat in motor_patterns(p):
            mp = pat / 2.0
            for sx in (-1, 1):
                for sy in (-1, 1):
                    motor_holes.append(circle(mx + sx * mp, my + sy * mp, p["motor_hole"] / 2))

    fc_holes = []
    for pat in p["fc_patterns"]:
        hh = pat / 2.0
        for sx in (-1, 1):
            for sy in (-1, 1):
                fc_holes.append(circle(sx * hh, sy * hh, p["fc_hole"] / 2))

    strap_slots = [
        box(-p["strap_x_len"] / 2, p["strap_y"] - p["strap_w"] / 2,
            p["strap_x_len"] / 2, p["strap_y"] + p["strap_w"] / 2),
        box(-p["strap_x_len"] / 2, -p["strap_y"] - p["strap_w"] / 2,
            p["strap_x_len"] / 2, -p["strap_y"] + p["strap_w"] / 2),
    ]

    zip_slots = []
    for a in ARM_ANGLES:
        for s_c in p["zip_s"]:
            zip_slots.append(local_rect(p, a, s_c, p["zip_len"], p["zip_w"]))

    ant_slots = []
    for yc in p["ant_y"]:
        ant_slots.append(box(p["ant_x"][0], yc - p["ant_w"] / 2,
                             p["ant_x"][1], yc + p["ant_w"] / 2))

    holes_base = unary_union(motor_holes + fc_holes + strap_slots + zip_slots + ant_slots)
    holes_upper = unary_union(fc_holes + strap_slots + ant_slots)

    base_plate = unary_union([center] + arms + pads)
    full_zt = unary_union([center] + arms + pads).difference(holes_base)

    # ---- post kamera ----
    gap = p["cam_gap"] / 2.0
    pt = p["cam_post_t"]
    posts = [
        box(p["cam_post_x0"], gap, p["cam_post_x1"], gap + pt),
        box(p["cam_post_x0"], -gap - pt, p["cam_post_x1"], -gap),
    ]
    pivot_holes = [
        circle(p["cam_pivot_x"], gap + pt / 2.0, p["cam_hole_d"] / 2),
        circle(p["cam_pivot_x"], -gap - pt / 2.0, p["cam_hole_d"] / 2),
    ]
    cam_hole_vol = sum(h.area for h in pivot_holes) * p["cam_post_h"]

    # ---- kantong pengurang massa pada pelat dasar (z 0..base_t-depth) ----
    # Aturan otomatis: erode pelat sebesar pocket_wall (dinding tepi tetap), lalu buang
    # area di sekitar lubang/slot, proyeksi rusuk, post kamera, dan pad motor.
    pocket_depth = p["pocket_depth"] if p.get("pocket_depth", 0) > 0 else 0.0
    wall = p["pocket_wall"]
    if pocket_depth > 0:
        rim = full_zt.buffer(-wall)
        # sudut dalam membulat: erode tambahan lalu dilate kembali
        rim = rim.buffer(-1.0).buffer(1.0)
        pocket_union = rim.difference(unary_union(holes_base).buffer(p["pocket_hole_margin"]))
        pocket_union = pocket_union.difference(unary_union(ribs).buffer(p["pocket_rib_margin"]))
        pocket_union = pocket_union.difference(unary_union(posts).buffer(1.5))
        pocket_union = pocket_union.difference(unary_union(pads).buffer(0.0))
        pocket_union = pocket_union.difference(boss.buffer(1.0))
        pocket_union = pocket_union.intersection(full_zt)
    else:
        pocket_union = Polygon()

    # z 0..t_pocket = pelat penuh; z t_pocket..base_t = pelat berlubang + kantong
    t_pocket = max(0.0, base_t - pocket_depth)
    base_solid = full_zt
    upper_plate = full_zt.difference(pocket_union)       # z t_pocket..base_t
    lower_plate = full_zt                                 # z 0..t_pocket
    boss_solid = boss.difference(unary_union(fc_holes + strap_slots + ant_slots))
    rib_solids = [r.difference(unary_union(zip_slots)) for r in ribs]


    b = backstop_geometry(p)

    # ---- volume ----
    V = {}
    V["pelat_dasar"] = lower_plate.area * t_pocket + upper_plate.area * (base_t - t_pocket)
    V["badan_atas"] = boss_solid.area * (center_t - base_t)
    V["rusuk"] = sum(r.area for r in rib_solids) * p["rib_h"]
    V["post_kamera"] = sum(po.area for po in posts) * p["cam_post_h"] - cam_hole_vol
    # catatan: lubang pivot menembus post sepanjang x (2 x tebal post), bukan sepanjang z;
    # koreksi volume: luas lubang x lebar post, bukan x tinggi post
    V["post_kamera"] += cam_hole_vol - sum(h.area for h in pivot_holes) * pt
    V["backstop"] = b["volume"]
    V_total = sum(V.values())
    mass_total = V_total * RHO_ABS

    # massa per lengan: pelat + pad di luar badan tengah + rusuk
    arm_pad_outer = unary_union(arms + pads).difference(center)
    V_arm_plate = arm_pad_outer.area * base_t
    mass_arm = (V_arm_plate + V["rusuk"]) / 4.0 * RHO_ABS
    V_arm_plate_each = V_arm_plate / 4.0

    s_root = center_ray_exit(p, 45.0)

    layers = [
        ("pelat_bawah", lower_plate, 0.0, t_pocket),
        ("pelat_atas", upper_plate, t_pocket, base_t),
        ("boss_fc", boss_solid, base_t, center_t),
        ("rusuk", unary_union(rib_solids), base_t, rib_top),
        ("post_kamera", unary_union(posts), 0.0, p["cam_post_h"]),
    ]

    all_geom = unary_union([base_plate] + posts)
    bbox = all_geom.bounds

    # ---------------- validasi geometri prop 3" ----------------
    prop_r = p["prop_dia"] / 2.0
    b = b
    th = math.radians(p["cam_tilt_deg"])
    ct, st = math.cos(th), math.sin(th)
    xp, zp, hc = p["cam_pivot_x"], p["cam_pivot_z"], p["cam_half"]

    # proyeksi 2D (XY) badan kamera 19x19 yang dimiringkan th
    cam_corners_3d = []
    for u in (-hc, hc):
        for v in (-hc, hc):
            for w in (-hc, hc):
                x = xp + u * ct - w * st
                y = v
                z = zp + u * st + w * ct
                cam_corners_3d.append((x, y, z))
    cam_footprint = Polygon([(c[0], c[1]) for c in cam_corners_3d]).convex_hull
    # tonjolan lensa (silinder sepanjang sumbu kamera)
    lens_front_x = xp + (hc + p["lens_protrusion"]) * ct
    lens_footprint = Point(lens_front_x, 0).buffer(p["lens_r"])
    cam_corridor = unary_union([cam_footprint, lens_footprint] +
                               [po.buffer(0.5) for po in posts] +
                               [b["profile_xz"].bounds and Polygon([
                                   (b["profile_xz"].bounds[0], -p["backstop_w"] / 2),
                                   (b["profile_xz"].bounds[2], -p["backstop_w"] / 2),
                                   (b["profile_xz"].bounds[2], p["backstop_w"] / 2),
                                   (b["profile_xz"].bounds[0], p["backstop_w"] / 2)])])

    motors_xy = [Point(mx, my) for mx, my in motors]
    d_min_motor = min(cam_corridor.distance(m_pt) for m_pt in motors_xy)
    clearance_prop_cam = d_min_motor - prop_r

    # jarak prop ke badan tengah (pelat) di bidang XY: min distance dari motor ke kotak badan tengah
    center_xy = rounded_square(p["center_size"], p["center_r"])
    d_motor_center = min(center_xy.distance(m_pt) for m_pt in motors_xy)
    clearance_prop_center = d_motor_center - prop_r
    # jarak prop ke rusuk lengan (tepi lengan pada arah melintang)
    d_arm = min(cam_corridor.distance(m_pt) for m_pt in motors_xy)  # (koridor kamera sudah dicek)

    inner_prop_r = motor_r - prop_r
    adjacent_gap = motor_r * math.sqrt(2.0) - p["prop_dia"]
    frame_max_r = max(abs(v) for v in bbox)
    z_prop_plane = base_t + 13.0                 # bidang putar prop di atas pad (motor 1404 + hub prop)

    validation = {
        "motor_radius": motor_r,
        "adjacent_motor_spacing": motor_r * math.sqrt(2.0),
        "prop_tip_gap_adjacent_mm": adjacent_gap,
        "frame_max_radius": frame_max_r,
        "prop_tip_radius": motor_r + prop_r,
        "prop_sweep_inner_radius_along_arm": inner_prop_r,
        "frame_inside_prop_disc": frame_max_r < motor_r + prop_r,
        "clearance_prop_to_center_body_mm": clearance_prop_center,
        "clearance_prop_to_camera_assembly_mm": clearance_prop_cam,
        "clearance_prop_to_camera_assembly_at_motor": d_min_motor,
        "z_prop_plane_above_bed_mm": z_prop_plane,
        "z_dangkal_max_above_bed_mm": max(rib_top, b["z_top"], p["cam_post_h"]),
        "prop_plane_above_rusuk_mm": z_prop_plane - rib_top,
        "pad_outer_radius": motor_r + pad_r,
        "pad_inside_prop_disc": (motor_r + pad_r) < (motor_r + prop_r),
        "camera_min_z_mm": min(c[2] for c in cam_corners_3d),
        "camera_max_z_mm": max(c[2] for c in cam_corners_3d),
        "camera_max_x_mm": max(c[0] for c in cam_corners_3d),
        "lens_tip_x_mm": lens_front_x,
    }

    return {
        "params": p,
        "center": center, "arms": arms, "pads": pads, "ribs": ribs,
        "base_plate": base_plate, "base_solid": base_solid,
        "boss": boss, "boss_solid": boss_solid,
        "pocket_union": pocket_union, "pocket_depth": pocket_depth,
        "lower_plate": lower_plate, "upper_plate": upper_plate, "t_pocket": t_pocket,
        "center_upper": boss_solid, "rib_solids": rib_solids,
        "rib_union": unary_union(rib_solids),
        "posts": posts, "pivot_holes": pivot_holes, "backstop": b, "layers": layers,
        "pad_r": pad_r, "motor_patterns": motor_patterns(p),
        "motor_holes": motor_holes, "fc_holes": fc_holes,
        "strap_slots": strap_slots, "zip_slots": zip_slots, "ant_slots": ant_slots,
        "motors": motors, "motor_r": motor_r,
        "volumes": V, "volume_total": V_total, "mass_total": mass_total,
        "mass_arm": mass_arm, "V_arm_plate_each": V_arm_plate_each,
        "V_arm_plate_outer": V_arm_plate,
        "s_root": s_root, "bbox": bbox, "rib_top": rib_top,
        "validation": validation,
    }


# --------------------------------------------------------------------------------------
# Penampang balok lengan (analisis struktur)
# --------------------------------------------------------------------------------------
def section_properties(params: dict, s: float) -> dict:
    """
    Penampang lengan pada jarak s dari pusat (sepanjang sumbu lengan; koordinat z naik).
    Pelat dasar: lebar w(s) x tebal base_t (z 0..base_t)
    Rusuk: b x h (z base_t..base_t+rib_h) bila rib_s0 <= s <= rib_s1
    Mengembalikan A (mm^2), I (mm^4), zbar, c_bot, c_top, Z_bot, Z_top (mm^3), J (mm^4).
    """
    p = params
    t = p["base_t"]
    w = 2.0 * arm_halfwidth(p, s)
    A_f, z_f = w * t, t / 2.0

    b_r, h = 0.0, 0.0
    if p["rib_s0"] <= s <= p["rib_s1"] and p["rib_h"] > 0:
        s0, s1, hw = p["rib_s0"], p["rib_s1"], p["rib_b"] / 2.0
        c, tip = p["rib_chamfer"], p["rib_tip_hw"]
        if s < s0 + c:
            hw_s = tip + (hw - tip) * (s - s0) / c
        elif s > s1 - c:
            hw_s = tip + (hw - tip) * (s1 - s) / c
        else:
            hw_s = hw
        b_r, h = 2.0 * hw_s, p["rib_h"]

    A_r, z_r = b_r * h, t + h / 2.0
    A = A_f + A_r
    zbar = (A_f * z_f + A_r * z_r) / A
    I = (w * t ** 3 / 12.0 + A_f * (zbar - z_f) ** 2 +
         b_r * h ** 3 / 12.0 + A_r * (z_r - zbar) ** 2)
    c_bot, c_top = zbar, (t + h) - zbar
    J = (w * t ** 3 + h * b_r ** 3) / 3.0
    return {"A": A, "I": I, "zbar": zbar, "c_bot": c_bot, "c_top": c_top,
            "Z_bot": I / c_bot, "Z_top": I / c_top, "J": J,
            "w": w, "b_rib": b_r, "h_rib": h}


if __name__ == "__main__":
    fr = build_frame()
    print(f"Total volume : {fr['volume_total']:.0f} mm^3")
    print(f"Total massa  : {fr['mass_total']:.2f} g (ABS, 100% infill)")
    for k, v in fr["volumes"].items():
        print(f"  {k:14s}: {v:8.0f} mm^3  ({v*RHO_ABS:5.2f} g)")
    print(f"Massa per lengan (pelat+pad+rusuk): {fr['mass_arm']:.2f} g")
    print(f"Motor radius : {fr['motor_r']:.2f} mm, s_root: {fr['s_root']:.2f} mm, L = {fr['motor_r']-fr['s_root']:.2f} mm")
    print(f"BBox: {[round(v,2) for v in fr['bbox']]}")
    for k, v in fr["validation"].items():
        print(f"  VALID {k}: {v}")
    for s in [28.2, 32, 38, 44, 45, 46, 50, 53]:
        sp = section_properties(default_params(), s)
        print(f"  s={s:5.1f}: w={sp['w']:5.1f} A={sp['A']:6.1f} I={sp['I']:6.1f} Zt={sp['Z_top']:5.1f} Zb={sp['Z_bot']:5.1f}")
