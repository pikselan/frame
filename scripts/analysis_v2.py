#!/usr/bin/env python3
"""F3-V2 — analisis struktur & sapuan ukuran (balok kantilever penampang saluran).

Model identik F3-ABS (kantilever, penampang eksak A/I/Z, integrasi numerik
defleksi, estimasi frekuensi) tetapi penampang lengan = pelat + DUA guard sisi
(channel / U-beam) alih-alih pelat + rusuk T.

Output: data/analysis_v2.json + docs/simulation_log_v2.txt
"""
import json
import math
import os
import sys
import warnings

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
warnings.filterwarnings("ignore")

import numpy as np
from scipy import integrate

import geometry_v2 as G2

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)

E_ABS = 2000.0        # MPa
G_ABS = 770.0         # MPa
SIG_Y = 30.0          # MPa yield ABS
SIG_ALLOW = 15.0      # batas aman statis (SF 2)
SIG_FATIGUE = 7.0     # batas lelah
SIG_BEARING = 25.0    # batas bearing ABS

LOAD = {
    "thrust_g": 320.0, "motor_mass_g": 10.0,
    "impact_g": [30.0, 100.0], "frame_mass_g": 45.0,
}


# ------------------------------------------------------------------ penampang
def section_v2(p: dict, s: float) -> dict:
    """Penampang lengan V2 pada jarak s dari pusat (pelat + 2 guard sisi)."""
    hw = G2.arm_hw(p, s)
    w = 2.0 * hw
    t = p["base_t"]
    A_f = w * t
    I_f = w * t ** 3 / 12.0
    z_f = t / 2.0

    cx = G2.motor_radius(p)
    wall_s1 = min(p["wall_s1"], cx - 16.0)
    A_w = I_w = 0.0
    z_w = p["base_t"] + p["wall_h"] / 2.0
    has_wall = p["wall_s0"] <= s <= wall_s1 and p["wall_h"] > 0
    if has_wall:
        # lebar pita (chamfer ujung)
        if s <= wall_s1 - p["wall_chamfer"]:
            band = p["wall_t"]
        else:
            band = p["wall_t"] + (p["wall_tip"] - p["wall_t"]) * \
                (s - (wall_s1 - p["wall_chamfer"])) / p["wall_chamfer"]
        A_w = 2.0 * band * p["wall_h"]
        I_w = 2.0 * band * p["wall_h"] ** 3 / 12.0

    # region pad (tanpa dinding, lebar pad)
    if s >= cx - 9.0:
        w = 2.0 * p["pad_hw"]
        A_f = w * t
        I_f = w * t ** 3 / 12.0
        A_w = I_w = 0.0

    A = A_f + A_w
    zbar = (A_f * z_f + A_w * z_w) / A
    I = I_f + A_f * (zbar - z_f) ** 2 + I_w + A_w * (z_w - zbar) ** 2
    J = (w * t ** 3) / 3.0 + (2.0 * (p["wall_t"] if has_wall else 0.0) *
                               p["wall_h"] ** 3) / 3.0
    return {"A": A, "I": I, "zbar": zbar,
            "Z_top": I / (p["base_t"] + (p["wall_h"] if has_wall else 0) - zbar),
            "Z_bot": I / zbar, "J": J, "has_wall": has_wall, "w": w}


def arm_mass_g(p: dict, fr: dict) -> float:
    """Massa satu lengan (pelat + guard) di luar badan tengah."""
    ss = np.linspace(fr["s_root"], G2.motor_radius(p), 60)
    v = 0.0
    for i in range(len(ss) - 1):
        a = section_v2(p, (ss[i] + ss[i + 1]) / 2)
        v += a["A"] * (ss[i + 1] - ss[i])
    return v * G2.RHO_ABS


# ------------------------------------------------------------------- beban
def arm_loads(p: dict, fr: dict):
    m_arm = arm_mass_g(p, fr)
    F_thrust = LOAD["thrust_g"] * 9.80665 / 1000.0
    loads = {"thrust": F_thrust, "m_arm": m_arm}
    for g in LOAD["impact_g"]:
        F = (LOAD["motor_mass_g"] + m_arm / 3.0) * g * 9.80665 / 1000.0
        loads[f"impact_{int(g)}g"] = F
    return loads


def arm_response(p: dict, fr: dict, F: float, L: float) -> dict:
    M = F * L
    sec = section_v2(p, fr["s_root"])
    s_top = M / sec["Z_top"]
    s_bot = M / sec["Z_bot"]

    def integrand(x):
        s = fr["s_root"] + x
        return (L - x) ** 2 / (E_ABS * section_v2(p, s)["I"])

    delta, _ = integrate.quad(integrand, 0.0, L, limit=120)
    delta *= F
    theta = math.degrees(math.atan(delta / L)) if L else 0.0
    return {"M": M, "sigma_top": s_top, "sigma_bot": s_bot,
            "delta": delta, "theta_deg": theta}


def arm_frequency(p: dict, fr: dict, L: float) -> dict:
    def integrand(x):
        s = fr["s_root"] + x
        return (L - x) ** 2 / (E_ABS * section_v2(p, s)["I"])

    val, _ = integrate.quad(integrand, 0.0, L, limit=120)
    k = 1.0 / val                                    # N/mm
    m_arm = arm_mass_g(p, fr)
    m_eff = (LOAD["motor_mass_g"] + 0.236 * m_arm) / 1000.0  # kg
    f = math.sqrt(k * 1000.0 / m_eff) / (2 * math.pi)        # Hz
    # yaw (torsi): St. Venant per lengan, 4 lengan paralel
    sec = section_v2(p, fr["s_root"] + 10)
    J_one = sec["J"]                                         # mm^4 / lengan
    K_th = 4 * (G_ABS * 1e6) * (J_one * 1e-12) / (L * 1e-3)  # N.m/rad
    Izz = 4 * (LOAD["motor_mass_g"] / 1000.0) * \
        (G2.motor_radius(p) / math.sqrt(2)) ** 2 * 1e-6       # kg.m^2
    f_yaw = math.sqrt(K_th / Izz) / (2 * math.pi)
    return {"k_N_per_mm": k, "m_eff_g": m_eff * 1000, "f_arm_Hz": f,
            "f_yaw_Hz": f_yaw, "J_one_mm4": J_one}


def bearing_stress(F_N: float, n_holes: float, d_mm: float, t_mm: float):
    sigma = F_N / (n_holes * d_mm * t_mm)
    return sigma, SIG_BEARING / sigma


# ----------------------------------------------------------------- sapuan
def sweep(p_base, fr_base, key, values, L):
    out = []
    import copy
    for v in values:
        p = copy.deepcopy(p_base)
        p[key] = v
        fr = G2.build_frame_v2(p)
        loads = arm_loads(p, fr)
        r = arm_response(p, fr, loads["impact_100g"], fr["L_arm"])
        fq = arm_frequency(p, fr, fr["L_arm"])
        out.append({"value": v, "mass_g": fr["mass_total"],
                    "sigma_100g": r["sigma_top"], "delta_100g": r["delta"],
                    "f_arm_Hz": fq["f_arm_Hz"]})
    return out


def main():
    p = G2.default_params_v2()
    fr = G2.build_frame_v2(p)
    L = fr["L_arm"]
    loads = arm_loads(p, fr)

    cases = {}
    for name, key in [("thrust", "thrust"), ("impact_30g", "impact_30g"),
                      ("impact_100g", "impact_100g")]:
        r = arm_response(p, fr, loads[key], L)
        r["SF_yield"] = SIG_Y / r["sigma_top"]
        r["SF_allow"] = SIG_ALLOW / r["sigma_top"]
        cases[name] = r
    fq = arm_frequency(p, fr, L)

    sec_root = section_v2(p, fr["s_root"])
    sec_mid = section_v2(p, 40.0)
    sec_pad = section_v2(p, G2.motor_radius(p) - 2.0)

    # bearing
    F100 = loads["impact_100g"]
    b_motor, sf_bm = bearing_stress(F100, 2, p["motor_hole"], p["base_t"])
    F_fc = LOAD["frame_mass_g"] * 100.0 * 9.80665 / 1000.0
    b_fc, sf_bf = bearing_stress(F_fc, 4, p["fc_hole"],
                                 p["base_t"] + 1.2)  # + mur di bawah
    # referensi pelat datar tanpa guard
    import copy
    p_flat = copy.deepcopy(p)
    p_flat["wall_h"] = 0.0
    fr_flat = G2.build_frame_v2(p_flat)
    r_flat = arm_response(p_flat, fr_flat, F100, fr_flat["L_arm"])
    fq_flat = arm_frequency(p_flat, fr_flat, fr_flat["L_arm"])

    # sapuan
    sweeps = {
        "base_t": sweep(p, fr, "base_t",
                        [1.5, 1.75, 2.0, 2.25, 2.5, 2.75, 3.0, 3.25, 3.5, 4.0], L),
        "wall_h": sweep(p, fr, "wall_h",
                        [0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0], L),
        "wheelbase": sweep(p, fr, "wheelbase",
                           [135.0, 140.0, 145.0, 150.0, 155.0, 160.0], L),
    }

    res = {
        "design": "F3-V2",
        "material": {"E_MPa": E_ABS, "G_MPa": G_ABS, "rho": G2.RHO_ABS,
                     "sigma_yield": SIG_Y, "sigma_allow": SIG_ALLOW,
                     "sigma_fatigue": SIG_FATIGUE, "sigma_bearing": SIG_BEARING},
        "load": LOAD,
        "mass_total_g": fr["mass_total"],
        "volume_mm3": fr["volume"],
        "s_root": fr["s_root"], "L_arm": L,
        "m_arm_g": loads["m_arm"],
        "section_root": sec_root, "section_mid_s40": sec_mid,
        "section_pad": sec_pad,
        "cases": cases, "frequency": fq,
        "bearing": {"motor": {"sigma": b_motor, "SF": sf_bm},
                    "fc": {"sigma": b_fc, "SF": sf_bf}},
        "flat_plate_ref": {"mass_g": fr_flat["mass_total"],
                           "sigma_100g": r_flat["sigma_top"],
                           "delta_100g": r_flat["delta"],
                           "f_arm_Hz": fq_flat["f_arm_Hz"]},
        "sweeps": sweeps,
        "validation": fr["validation"],
        "hardware": {"standoff": "6x M2 x 25 mm",
                     "mass_est_g": 6 * 0.35},
    }
    res["mass_assembly_g"] = fr["mass_total"] + res["hardware"]["mass_est_g"]

    os.makedirs(os.path.join(ROOT, "data"), exist_ok=True)
    with open(os.path.join(ROOT, "data", "analysis_v2.json"), "w") as f:
        json.dump(res, f, indent=1, default=float)

    # ---- log ----
    Lst = []
    A = Lst.append
    A("=" * 78)
    A("F3-V2 — RINGKASAN HASIL SIMULASI (dua pelat + guard sisi)")
    A("=" * 78)
    A(f"Massa cetak (ABS 100% infill): {fr['mass_total']:.2f} g  "
      f"(volume {fr['volume']['total']:.0f} mm^3)")
    for k, v in fr["volume"].items():
        if k != "total":
            A(f"   - {k:14s} {v:8.0f} mm^3  {v*G2.RHO_ABS:6.2f} g")
    A(f"+ 6x stand-off M2x25 (~{res['hardware']['mass_est_g']:.1f} g) "
      f"-> rakitan ± {res['mass_assembly_g']:.1f} g")
    A("")
    A(f"Kantilever L = {L:.2f} mm (root s={fr['s_root']:.2f} mm, "
      f"motor r={G2.motor_radius(p):.2f} mm), massa lengan = {loads['m_arm']:.2f} g")
    A(f"Penampang root: A={sec_root['A']:.1f} mm2  I={sec_root['I']:.1f} mm4  "
      f"Zt={sec_root['Z_top']:.1f}  Zb={sec_root['Z_bot']:.1f}  "
      f"zbar={sec_root['zbar']:.2f}")
    for name in ["thrust", "impact_30g", "impact_100g"]:
        c = cases[name]
        A(f"{name:12s}: M={c['M']:7.2f} N.mm  sigma_top={c['sigma_top']:5.2f}  "
          f"sigma_bot={c['sigma_bot']:5.2f} MPa  delta={c['delta']:.3f} mm "
          f"({c['theta_deg']:.2f} deg)  SF_yield={c['SF_yield']:.2f}")
    A(f"SF lelah dorong maks: {SIG_FATIGUE/cases['thrust']['sigma_top']:.2f}")
    A("")
    A(f"Kekakuan ujung k = {fq['k_N_per_mm']:.2f} N/mm, "
      f"m_eff = {fq['m_eff_g']:.2f} g")
    A(f"Frekuensi lentur lengan: {fq['f_arm_Hz']:.1f} Hz, "
      f"yaw (torsi): {fq['f_yaw_Hz']:.1f} Hz")
    A(f"Bearing baut motor M2 (impak 100 g): {b_motor:.2f} MPa (SF {sf_bm:.1f})")
    A(f"Bearing baut FC M2: {b_fc:.2f} MPa (SF {sf_bf:.1f})")
    A("")
    A("Referensi pelat datar TANPA guard:")
    A(f"   m={fr_flat['mass_total']:.2f} g  sigma_100g={r_flat['sigma_top']:.1f} MPa"
      f"  delta={r_flat['delta']:.2f} mm  f={fq_flat['f_arm_Hz']:.0f} Hz")
    A("")
    A("Validasi V2:")
    for k, v in fr["validation"].items():
        A(f"   {k}: {v}")
    A("")
    for key, rows in sweeps.items():
        A(f"Sweep {key}:")
        for r in rows:
            A(f"   {key}= {r['value']:6.2f}  m={r['mass_g']:5.2f} g  "
              f"sig_100g={r['sigma_100g']:5.1f} MPa  d={r['delta_100g']:.2f} mm"
              f"  f={r['f_arm_Hz']:4.0f} Hz")
        A("")
    A(f"Data disimpan: {os.path.join(ROOT, 'data', 'analysis_v2.json')}")
    txt = "\n".join(Lst)
    with open(os.path.join(ROOT, "docs", "simulation_log_v2.txt"), "w") as f:
        f.write(txt + "\n")
    print(txt)


if __name__ == "__main__":
    main()
