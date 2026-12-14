"""
Analisis struktur & simulasi ukuran frame drone 3" ABS (True-X, cetak 1 lembar).

Menghitung:
  - massa & volume (dari geometri nyata, scripts/geometry.py)
  - sifat penampang lengan sepanjang bentang (A, I, Z, J)
  - tegangan lentur & geser akibat dorong maksimum dan impak
  - defleksi ujung lengan
  - frekuensi pribadi: lentur lengan, roll/pitch, torsi/yaw (estimasi)
  - tekuk lokal & bearing baut (FDM ABS)
  - validasi geometri untuk baling-baling 3 inci
  - sapuan parameter tebal pelat & tinggi rusuk (memilih ukuran "tepat")

Output: stdout + data/analysis.json (dipakai scripts/render.py)
"""
from __future__ import annotations

import copy
import json
import math
import os
import sys
import warnings

import numpy as np
from scipy import integrate

warnings.filterwarnings("ignore", category=integrate.IntegrationWarning)

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
from geometry import (default_params, build_frame, section_properties, RHO_ABS,
                      center_ray_exit)

# --------------------------------------------------------------------------------------
# Asumsi material ABS FDM (konservatif)
# --------------------------------------------------------------------------------------
MAT = {
    "E": 2000.0,                    # MPa, ABS FDM (1800-2300)
    "G": 770.0,                     # MPa, G = E / 2.6
    "rho": RHO_ABS,                 # g/mm^3
    "sigma_y": 30.0,                # MPa, yield ABS FDM (lapisan Z lebih rendah)
    "sigma_allow_static": 15.0,     # MPa, SF 2
    "sigma_allow_fatigue": 7.0,     # MPa, beban siklik (SF 4.3 vs yield)
    "tau_allow": 8.0,               # MPa, geser interlaminar
    "sigma_bearing": 25.0,          # MPa, bearing lokal (crush) ABS FDM
}

# --------------------------------------------------------------------------------------
# Beban
# --------------------------------------------------------------------------------------
LOAD = {
    "thrust_max_per_motor": 320.0,  # g, statis maks 1 motor (1404/1504 + prop 3")
    "motor_mass": 10.0,             # g, motor 1404 + prop 3" + mur + kabel
    "impact_g_low": 30.0,           # g, hard landing / crash ringan di 1 ujung lengan
    "impact_g_high": 100.0,         # g, crash langsung di 1 ujung lengan
    "frame_mass": 45.0,             # g, massa total frame utk bearing FC (termasuk elektronik ringan)
}

P = default_params()
FR = build_frame(P)
G0 = 9.81


# --------------------------------------------------------------------------------------
# Fungsi bantu berulang (dipakai juga untuk sapuan parameter)
# --------------------------------------------------------------------------------------
def arm_loads(fr: dict, params: dict):
    """Gaya impak ekuivalen di ujung lengan: motor+prop di ujung + 1/3 massa lengan."""
    L = fr["motor_r"] - fr["s_root"]
    m_motor = LOAD["motor_mass"] / 1000.0
    m_arm = fr["mass_arm"] / 1000.0
    out = {}
    for key in ("low", "high"):
        G = LOAD[f"impact_g_{key}"]
        out[key] = (m_motor + m_arm / 3.0) * G * G0  # N
    return out, L


def arm_response(fr: dict, params: dict, F: float, L: float):
    """Tegangan lentur root (serat atas, sisi tarik) dan defleksi ujung untuk beban titik F (N)."""
    s_root = fr["s_root"]
    sec0 = section_properties(params, s_root)
    M = F * L
    sig_top = M / sec0["Z_top"]
    sig_bot = M / sec0["Z_bot"]
    d, _ = integrate.quad(
        lambda x: F * (L - x) ** 2 / (MAT["E"] * section_properties(params, float(s_root + x))["I"]),
        0.0, L, limit=400)
    return {"M": M, "sigma_top": sig_top, "sigma_bot": sig_bot, "delta": d,
            "theta_deg": math.degrees(math.atan(d / L))}


def arm_frequency(fr: dict, params: dict, L: float):
    s_root = fr["s_root"]
    d1, _ = integrate.quad(
        lambda x: (L - x) ** 2 / (MAT["E"] * section_properties(params, float(s_root + x))["I"]),
        0.0, L, limit=400)
    k = 1.0 / d1                                  # N/mm
    m_eff_kg = LOAD["motor_mass"] / 1000.0 + 0.236 * fr["mass_arm"] / 1000.0
    f = (1.0 / (2 * math.pi)) * math.sqrt(k * 1000.0 / m_eff_kg)
    return {"delta_1N": d1, "k_N_per_mm": k, "m_eff_g": m_eff_kg * 1000.0,
            "f_arm_Hz": f, "f_roll_Hz": f}


def sweep_point(mods: dict):
    q = copy.deepcopy(default_params())
    q.update(mods)
    fr = build_frame(q)
    loads, L = arm_loads(fr, q)
    sec0 = section_properties(q, fr["s_root"])
    resp_lo = arm_response(fr, q, loads["low"], L)
    resp_hi = arm_response(fr, q, loads["high"], L)
    freq = arm_frequency(fr, q, L)
    return {
        "mass_g": fr["mass_total"], "L": L,
        "sigma_low_MPa": resp_lo["sigma_top"], "sigma_high_MPa": resp_hi["sigma_top"],
        "delta_low_mm": resp_lo["delta"], "delta_high_mm": resp_hi["delta"],
        "freq_Hz": freq["f_arm_Hz"], "I_root": sec0["I"], "Z_top_root": sec0["Z_top"],
    }


def analyze():
    p = P
    fr = FR
    res = {"mat": MAT, "load": LOAD, "params": p}
    L = fr["motor_r"] - fr["s_root"]
    s_root = fr["s_root"]

    # ---------------- properti penampang sepanjang lengan ----------------
    ss = np.linspace(s_root, fr["motor_r"], 160)
    secs = [section_properties(p, float(s)) for s in ss]
    res["section_samples"] = {
        "s": ss.tolist(),
        "A": [x["A"] for x in secs], "I": [x["I"] for x in secs],
        "Z_bot": [x["Z_bot"] for x in secs], "Z_top": [x["Z_top"] for x in secs],
        "w": [x["w"] for x in secs], "J": [x["J"] for x in secs],
    }
    res["key_sections"] = {f"{s:.1f}": section_properties(p, s)
                           for s in [s_root, 30, 34, 38, 42, 44, 45, 46, 50, 53, 60, 68, 75]}

    # ---------------- 1. dorong statis maksimum ----------------
    T_N = LOAD["thrust_max_per_motor"] * G0 / 1000.0
    r_thrust = arm_response(fr, p, T_N, L)

    # ---------------- 2. impak ----------------
    loads, _ = arm_loads(fr, p)
    r_low = arm_response(fr, p, loads["low"], L)
    r_high = arm_response(fr, p, loads["high"], L)

    # tegangan sepanjang lengan pada impak tinggi
    x_from_root = ss - s_root
    Mx = loads["high"] * (L - x_from_root)
    sig_x = np.maximum(Mx / np.array(res["section_samples"]["Z_top"]),
                       Mx / np.array(res["section_samples"]["Z_bot"]))
    idx = int(np.argmax(sig_x))

    res["bending"] = {
        "L": L, "s_root": s_root,
        "T_N": T_N,
        "thrust": {k: float(v) for k, v in r_thrust.items()},
        "impact_low": {k: float(v) for k, v in r_low.items()},
        "impact_high": {k: float(v) for k, v in r_high.items()},
        "F_impact_low_N": loads["low"], "F_impact_high_N": loads["high"],
        "sigma_max_along_arm_high_MPa": float(sig_x[idx]),
        "sigma_max_along_arm_at_s": float(ss[idx]),
        "SF_yield_impact_low": MAT["sigma_y"] / r_low["sigma_top"],
        "SF_yield_impact_high": MAT["sigma_y"] / r_high["sigma_top"],
        "SF_allow_static_impact_high": MAT["sigma_allow_static"] / r_high["sigma_top"],
        "SF_fatigue_thrust": MAT["sigma_allow_fatigue"] / r_thrust["sigma_top"],
    }

    # ---------------- 3. frekuensi pribadi ----------------
    freq = arm_frequency(fr, p, L)
    # torsi/yaw: penampang terbuka T-beam, k_t = G*J/L
    sec_root = section_properties(p, s_root)
    sec_mid = section_properties(p, 36.0)
    J_eff = 0.5 * (sec_root["J"] + sec_mid["J"])
    k_t = MAT["G"] * J_eff / L                      # N.mm/rad per lengan
    q_m = fr["motor_r"] / math.sqrt(2.0)            # koordinat motor x=y
    I_zz = 4.0 * (LOAD["motor_mass"] / 1000.0) * (q_m ** 2) * 1e-6  # kg.m^2 (x,y dalam mm -> m)
    K_theta = 4.0 * k_t * 1e-3                      # N.m/rad
    f_yaw = (1.0 / (2 * math.pi)) * math.sqrt(K_theta / I_zz)
    res["vibration"] = {
        **freq,
        "J_eff_mm4": J_eff, "k_torsion_Nmm_per_rad": k_t,
        "f_yaw_est_Hz": f_yaw,
    }

    # ---------------- 4. tekuk lokal rusuk ----------------
    rib_b, rib_h = p["rib_b"], p["rib_h"]
    sigma_cr = 0.5 * MAT["E"] * (rib_b / rib_h) ** 2
    res["buckling"] = {
        "rib_b": rib_b, "rib_h": rib_h,
        "sigma_cr_local_MPa": sigma_cr,
        "SF_vs_impact_high_compression": sigma_cr / r_high["sigma_top"],
    }

    # ---------------- 5. bearing baut ----------------
    t_pad = p["base_t"]
    d_bolt = 2.0
    # 2 dari 4 baut motor menahan geser impak (konservatif)
    sigma_b_motor_low = loads["low"] / (2 * d_bolt * t_pad)
    sigma_b_motor_high = loads["high"] / (2 * d_bolt * t_pad)
    F_fc = (LOAD["frame_mass"] / 1000.0) * LOAD["impact_g_high"] * G0
    sigma_b_fc = F_fc / (4 * d_bolt * p["center_t"])
    res["bearing"] = {
        "pad_t_mm": t_pad,
        "bearing_motor_low_MPa": sigma_b_motor_low,
        "bearing_motor_high_MPa": sigma_b_motor_high,
        "SF_bearing_motor_high": MAT["sigma_bearing"] / sigma_b_motor_high,
        "bearing_fc_MPa": sigma_b_fc,
        "SF_bearing_fc": MAT["sigma_bearing"] / sigma_b_fc,
    }

    # ---------------- 6. massa ----------------
    res["mass"] = {
        "total_g": fr["mass_total"],
        "per_arm_g": fr["mass_arm"],
        "volumes": fr["volumes"],
        "volume_total_mm3": fr["volume_total"],
        "V_arm_plate_each_mm3": fr["V_arm_plate_each"],
        "breakdown_pct": {k: 100.0 * v / fr["volume_total"] for k, v in fr["volumes"].items()},
    }
    res["validation"] = fr["validation"]

    # ---------------- 7. sapuan tebal pelat ----------------
    sweep_t = []
    for bt in np.arange(1.5, 4.01, 0.25):
        r = sweep_point({"base_t": float(bt), "center_t": float(max(4.0, bt + 1.6))})
        r["base_t"] = float(bt)
        sweep_t.append(r)
    res["sweep_base_t"] = sweep_t

    # ---------------- 8. sapuan tinggi rusuk ----------------
    sweep_h = []
    for rh in np.arange(0.0, 8.01, 0.5):
        r = sweep_point({"rib_h": float(rh)})
        r["rib_h"] = float(rh)
        sweep_h.append(r)
    res["sweep_rib_h"] = sweep_h

    # ---------------- 9. sapuan lebar lengan root ----------------
    sweep_w = []
    for w in np.arange(10.0, 18.01, 1.0):
        r = sweep_point({"arm_root_w": float(w)})
        r["arm_root_w"] = float(w)
        sweep_w.append(r)
    res["sweep_arm_root_w"] = sweep_w

    # ---------------- 10. sapuan wheelbase (ukuran frame) ----------------
    sweep_wb = []
    for wb in [135.0, 140.0, 145.0, 150.0, 155.0, 160.0]:
        r = sweep_point({"wheelbase": float(wb)})
        r["wheelbase"] = float(wb)
        sweep_wb.append(r)
    res["sweep_wheelbase"] = sweep_wb

    # ---------------- 11. perbandingan massa: pelat datar tanpa rusuk ----------------
    flat = sweep_point({"rib_h": 0.0})
    res["flat_plate_reference"] = flat

    return res


def _print():
    res = analyze()
    print("=" * 78)
    print("F3-ABS — RINGKASAN HASIL SIMULASI")
    print("=" * 78)
    m = res["mass"]
    print(f"Massa total (ABS 100% infill) : {m['total_g']:.2f} g  (volume {m['volume_total_mm3']:.0f} mm^3)")
    for k, v in m["volumes"].items():
        print(f"   - {k:14s} {v:8.0f} mm^3  {v*RHO_ABS:5.2f} g  ({m['breakdown_pct'][k]:4.1f}%)")
    b = res["bending"]
    print(f"\nKantilever L = {b['L']:.2f} mm (root s={b['s_root']:.2f} mm, motor r={FR['motor_r']:.2f} mm)")
    for name, key in [("Dorong maks 320 g", "thrust"),
                      (f"Impak {LOAD['impact_g_low']:.0f} g", "impact_low"),
                      (f"Impak {LOAD['impact_g_high']:.0f} g", "impact_high")]:
        r = b[key]
        print(f"{name:18s}: M={r['M']:7.2f} N.mm  sigma_atas={r['sigma_top']:5.2f} MPa  "
              f"sigma_bawah={r['sigma_bot']:5.2f} MPa  delta={r['delta']:.3f} mm ({r['theta_deg']:.2f}°)")
    print(f"SF yield (impak {LOAD['impact_g_low']:.0f} g)  : {b['SF_yield_impact_low']:.2f}")
    print(f"SF yield (impak {LOAD['impact_g_high']:.0f} g) : {b['SF_yield_impact_high']:.2f}")
    print(f"SF allow statis (SF=2) impak {LOAD['impact_g_high']:.0f} g: {b['SF_allow_static_impact_high']:.2f}")
    print(f"SF lelah dorong maks : {b['SF_fatigue_thrust']:.2f}")
    v = res["vibration"]
    print(f"\nKekakuan ujung k = {v['k_N_per_mm']:.2f} N/mm, m_eff = {v['m_eff_g']:.2f} g")
    print(f"Frekuensi lentur lengan / roll-pitch : {v['f_arm_Hz']:.1f} Hz")
    print(f"Estimasi frekuensi yaw (torsi)       : {v['f_yaw_est_Hz']:.1f} Hz")
    k = res["buckling"]
    print(f"Tegangan kritis tekuk lokal rusuk : {k['sigma_cr_local_MPa']:.0f} MPa  (SF {k['SF_vs_impact_high_compression']:.0f})")
    br = res["bearing"]
    print(f"Bearing baut motor M2 (impak {LOAD['impact_g_high']:.0f} g): {br['bearing_motor_high_MPa']:.1f} MPa (SF {br['SF_bearing_motor_high']:.1f})")
    print(f"Bearing baut FC M2 (impak {LOAD['impact_g_high']:.0f} g)    : {br['bearing_fc_MPa']:.1f} MPa (SF {br['SF_bearing_fc']:.1f})")
    print("\nValidasi prop 3\":")
    for kk, vv in res["validation"].items():
        print(f"   {kk}: {vv}")
    for title, key, col in [("Sweep tebal pelat", "sweep_base_t", "base_t"),
                            ("Sweep tinggi rusuk", "sweep_rib_h", "rib_h"),
                            ("Sweep lebar root lengan", "sweep_arm_root_w", "arm_root_w"),
                            ("Sweep wheelbase", "sweep_wheelbase", "wheelbase")]:
        print(f"\n{title}:")
        for r in res[key]:
            print(f"   {col}={r[col]:6.2f}  m={r['mass_g']:5.2f} g  sig_{LOAD['impact_g_high']:.0f}g={r['sigma_high_MPa']:5.1f} MPa  "
                  f"d={r['delta_high_mm']:.2f} mm  f={r['freq_Hz']:5.0f} Hz")
    print(f"\nReferensi pelat datar tanpa rusuk: m={res['flat_plate_reference']['mass_g']:.2f} g, "
          f"sig={res['flat_plate_reference']['sigma_high_MPa']:.1f} MPa, f={res['flat_plate_reference']['freq_Hz']:.0f} Hz")
    return res


if __name__ == "__main__":
    res = _print()
    os.makedirs(os.path.join(ROOT, "data"), exist_ok=True)
    outp = os.path.join(ROOT, "data", "analysis.json")
    with open(outp, "w") as f:
        json.dump(res, f, indent=1)
    print(f"\nData disimpan: {outp}")
