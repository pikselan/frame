# F3-V2 — Varian Futuristik Dua Pelat (Bottom + Top Plate) + Stand-off M2×25

F3-V2 adalah varian **gaya** dari F3-ABS: frame tetap kelas 3 inci True-X 150 mm, ABS
cetak 3D, tetapi dengan arsitektur **dua pelat terpisah yang disambung 6 stand-off
M2×25 mm** — pola frame freestyle modern (lihat referensi: bottom plate utuh + top plate
strip dengan garpu depan), dengan sentuhan futuristik: **siluet fasat (bersudut)** pada
pelat, lengan, pad motor, dan jendela ringkas.

Dokumen ini adalah pasangan [`DESIGN_DETAIL.md`](DESIGN_DETAIL.md) (F3-ABS). Ringkasan
praktis ada di [`../README.md`](../README.md).

- Geometri: [`../scripts/geometry_v2.py`](../scripts/geometry_v2.py)
- Simulasi: [`../scripts/analysis_v2.py`](../scripts/analysis_v2.py) →
  [`../data/analysis_v2.json`](../data/analysis_v2.json),
  [`simulation_log_v2.txt`](simulation_log_v2.txt)
- Gambar: `design/v2_*.jpg` · STL: `design/F3-V2_bottom.stl`, `design/F3-V2_top.stl`

---

## 1. Apa yang berbeda dari F3-ABS

| Aspek | F3-ABS (satu lembar) | **F3-V2 (dua pelat)** |
|---|---|---|
| Arsitektur | Satu cetakan: pelat + rusuk + post menyatu | **Pelat bawah** (struktur) + **pelat atas** (penutup/strap) + **6 stand-off M2×25** |
| Kekakuan lengan | Pelat 2,8 + rusuk T 3,6×6,0 (I ≈ 329 mm⁴) | Pelat 2,8 + **guard sisi dua sisi** 2,8×6,0 = saluran U (I ≈ **424 mm⁴**) |
| Baterai | Strap melalui pelat tengah | **Di atas pelat atas**, 2 slot strap |
| Kamera | Post integral + backstop | Sama (post integral di pelat bawah) — kamera **di antara dua pelat** |
| Massa cetak | 18,03 g | **23,40 g** (+ rakitan stand-off ±2,1 g → ±25,5 g) |
| σ impak 100 g | 8,77 MPa (SF 3,4) | **6,22 MPa (SF 4,8)** |
| Frekuensi lentur | 188 Hz | 165 Hz (yaw 82 Hz) |
| Gaya | Minimalis polos | **Futuristik fasat**, profil dua pelat |

Pertambahan massa 5,4 g adalah harga gaya dua pelat + stand-off + guard penuh; sebagai
gantinya V2 justru **lebih kuat** (σ 6,2 vs 8,8 MPa) karena penampang saluran U dua dinding.

---

## 2. Konsep & alasan tiap keputusan

1. **Dua pelat + stand-off M2×25.** Pelat bawah memikul semua beban (lengan, motor, FC,
   kamera); pelat atas hanya melindungi stack, memperkuat rangkaian secara torsi (portal
   antar stand-off), dan menjadi dudukan baterai. Jarak 25 mm = ruang yang pas untuk
   kamera 19×19 miring 20° (rentang vertikal kamera 24,4 mm).
2. **Guard sisi (saluran U) di kedua sisi lengan.** Momen inersia penampang adalah
   fungsi tinggi ketiga: dua dinding 2,8 mm setinggi 6 mm di tepi pelat menaikkan I dari
   ≈19 mm⁴ (pelat datar) menjadi **≈424 mm⁴ di akar** — 22× lipat — dengan tambahan
   hanya 4,55 g. Dinding sekaligus menjadi **guard** yang melindungi sisi lengan dari
   benturan samping dan menutupi tepi pelat (tampilan bersudut/futuristik).
3. **Siluet fasat.** Badan oktagon (chamfer 7 mm), lengan berprofil bertingkat
   (fasat 14→17 mm dan 46→50 mm), pad motor menunjuk (hidung 10,5 mm), pelat atas
   dengan garpu depan bervasad + 4 jendela trapesium. Semua tepi lurus-sudut → estetika
   frame karbon modern, sekaligus memudahkan toolpath.
4. **Kantong massa 1,4 mm di pelat bawah** (sisi atas, dihindari dari dinding guard,
   lubang, dan tepi) — 505 mm², hemat 0,74 g, sisi bawah tetap rata untuk adesi bed.
5. **Pelat atas tipis 1,8 mm** dengan jendela ringkas — baterai hanya menarik strap ke
   bawah ke arah pelat bawah, jadi kekakuan lentur pelat atas tidak kritis.
6. **Kamera & lensa lewat di celah garpu.** Kamera miring 20° menonjol 1,4 mm di atas
   bidang pelat — aman karena tepat di antara dua prong garpu (bukaan 20,4 mm vs lebar
   kamera 19 mm, sisa 0,7 mm per sisi); ujung lensa (x = 47,3) keluar 2,8 mm dari ujung
   garpu (x = 44,5) sehingga lensa tidak terhalang.

---

## 3. Parameter utama (`default_params_v2()`)

| Grup | Parameter | Nilai |
|---|---|---|
| Layout | wheelbase / prop | 150 mm True-X / 3" (76,2 mm) |
| Pelat bawah | tebal / badan | 2,8 mm / oktagon 44×44 (chamfer 7) |
| | profil lengan (s, halfwidth) | (10, 6,75) → (14, 6,75) → (17, 5,4) → (46, 5,0) → (50, 4,1) → (68, 4,0) |
| | pad motor | menunjuk: hidung +10,5, halfwidth 9,2, belakang cx−9 |
| Guard sisi | wall_t × wall_h | 2,8 × 6,0 mm, s = 25,5 … 59 (chamfer ujung 3 mm → lebar 1,2) |
| Stand-off | tinggi / lubang / posisi | 25,0 mm / Ø2,4 / (16,±6), (−17,±14), (−18,5,±5) |
| Pelat atas | tebal / ukuran | 1,8 mm / panjang 90,5 (−46…44,5), lebar 34 |
| | garpu | mulai x = 20, bukaan ±10,2, fasat dasar 4 mm, ujung chamfer 3,5 |
| | slot strap | 21×2,6 pada y = ±14 |
| | jendela | 4 trapesium (x 3…13 & −13…−5, y 5…11) |
| Kamera | sama dgn F3-ABS | 19×19, tilt 20°, post x 22…34.5 tinggi 20,5, engsel (29, 17), lensa +10 r 6,5 |
| Backstop | sama dgn F3-ABS | t 2,4, lebar 14, miring 20° + gusset 5×7, dasar z = 2,8 |
| Kantong | dalam / dinding | 1,4 mm / 2,5 mm (margin dinding guard 1,2, lubang 2,0, post 1,5) |
| Slot | zip-tie lengan / antena | s = 34 & 44 (4,5×1,8, di antara dinding) / x −20…−16, y ±(8…9,8) |

---

## 4. Simulasi (hasil)

Model identik F3-ABS: kantilever penampang eksak, beban dorong 320 g/motor + impak
30 g & 100 g, E = 2000 MPa, σ_yield 30 MPa (konservatif ABS FDM). Yang berubah hanya
fungsi penampang: **pelat + dua dinding guard** (saluran U).

**Penampang akar (s = 26,16 mm, tepi badan):** A = 63,1 mm², **I = 424,4 mm⁴**,
z̄ = 3,74 mm, Z_atas = 83,9 mm³, Z_bawah = 113,4 mm³, J (torsion) = 478 mm⁴.
Kantilever L = 48,84 mm, massa lengan 2,68 g.

| Beban | M (N·mm) | σ atas (MPa) | σ bawah (MPa) | δ (mm) | SF yield |
|---|---|---|---|---|---|
| Dorong maks 320 g | 153,3 | **1,83** | 1,35 | 0,274 (0,32°) | 16,4 |
| Impak 30 g | 156,5 | **1,87** | 1,38 | 0,279 | 16,1 |
| Impak 100 g | 521,8 | **6,22** | 4,60 | 0,931 (1,09°) | **4,82** |

- SF lelah dorong maks (7 MPa): **3,83**
- Kekakuan ujung k = 11,47 N/mm, m_eff = 10,63 g → **f lentur 165,3 Hz**
- **Yaw (torsi St. Venant 4 lengan): 82,4 Hz** (J per lengan 478 mm⁴)
- Bearing baut motor M2 impak 100 g: 0,79 MPa (SF 31); FC M2: 1,15 MPa (SF 22)

**Referensi pelat datar tanpa guard** (sisanya sama): 18,86 g, σ 37,9 MPa (patah),
δ 11,45 mm, f 48 Hz → guard sisi mengubah kegagalan menjadi SF 4,8 hanya dengan +4,55 g.

### Sapuan ukuran

**Tebal pelat** (guard 6 mm tetap):

| base_t (mm) | 1,5 | 2,0 | 2,5 | **2,8** | 3,0 | 3,5 | 4,0 |
|---|---|---|---|---|---|---|---|
| massa (g) | 17,75 | 19,92 | 22,10 | **23,40** | 24,27 | 26,45 | 28,62 |
| σ 100 g (MPa) | 8,4 | 7,4 | 6,6 | **6,2** | 6,0 | 5,4 | 4,9 |
| f (Hz) | 84 | 117 | 148 | **165** | 176 | 203 | 228 |

2,8 mm = lutut kurva (f 165 Hz, SF 4,8) — konsisten dengan F3-ABS.

**Tinggi guard** (pelat 2,8 tetap):

| wall_h (mm) | 0 | 2 | 4 | 5 | **6** | 7 | 8 |
|---|---|---|---|---|---|---|---|
| massa (g) | 18,86 | 20,37 | 21,89 | 22,65 | **23,40** | 24,16 | 24,92 |
| σ 100 g (MPa) | 36,6 | 20,0 | 10,3 | 7,9 | **6,2** | 5,0 | 4,2 |
| f (Hz) | 48 | 87 | 131 | 150 | **165** | 178 | 189 |

Tanpa guard (0 mm) lengan patah; 6 mm = titik seimbang (rasio tinggi/lebar dinding 2,1).

**Wheelbase:**

| WB (mm) | 135 | 140 | 145 | **150** | 155 | 160 |
|---|---|---|---|---|---|---|
| massa (g) | 21,65 | 22,23 | 22,82 | **23,40** | 23,64 | 23,88 |
| σ 100 g (MPa) | 5,19 | 5,53 | 5,87 | **6,22** | 6,55 | 6,88 |
| f (Hz) | 188 | 180 | 173 | **165** | 141 | 122 |
| bilah → kamera | **−0,8 (tabrakan)** | 1,5 | 3,8 | **6,2** | 8,5 | 10,9 |

150 mm = wheelbase terkecil yang bebas tabrakan bilah–kamera dengan margin 6,2 mm
(jarak kamera identik dengan F3-ABS), sekaligus f 165 Hz.

---

## 5. Validasi antar-komponen (terukur dari geometri)

| Cek | Hasil |
|---|---|
| Gap ujung bilah bersebelahan | 29,9 mm |
| Bilah → badan tengah | 10,7 mm |
| Bilah → rakitan kamera (post+kamera+lensa) | **7,0 mm** |
| Bilah → badan stand-off | 13,0 mm |
| Pelat atas di atas bidang prop | +12,0 mm (z 27,8 vs 15,8) — aman berapa pun XY |
| Kamera di bawah pelat padat (x ≤ 20) | maks z 23,8 → sisa **3,98 mm** |
| Kamera ↔ prong garpu (lateral) | **0,7 mm** (bukaan 20,4 vs kamera 19) |
| Ujung lensa melewati garpu | +2,8 mm |
| Backstop → pelat atas | 1,07 mm |
| Post → pelat atas | 7,3 mm |
| Kamera di atas bed (min z) | 4,8 mm |
| Radius luar frame (hidung pad) | 85,5 mm < 113,1 mm cakram prop ✓ |
| Wheelbase diagonal | 150 mm (True-X) |

---

## 6. Cetak & perakitan

**Cetak (2 file STL, keduanya alas rata, tanpa support):**

1. `F3-V2_bottom.stl` — pelat bawah menghadap bed (z = 0): badan + lengan + pad +
   post kamera + backstop + guard sisi tumbuh ke atas. Nozzle 0,4, layer 0,2,
   dinding 3–4, **infill 100%** (massa 23,4 g sesuai simulasi). Guard tinggi 6 mm aman
   dicetak vertikal (dinding tegak).
2. `F3-V2_top.stl` — pelat atas menghadap bed (bagian halus menghadap baterai).
3. ABS: bed 95–105 °C, ruang tertutup, kipas part minim; ream semua lubang Ø2,4 → 2,1 mm.

**Perakitan:**

1. Pasang 4 motor 1404/1504 (baut M2×5–6) ke pad; kabel lewat celah antara guard.
2. Rakit stack FC (20×20 atau 25,5×25.5) ke pelat bawah — baut M2 menembus 2,8 mm.
3. Kamera 19×19: baut engsel M2 di (29, 17) melalui dua post, kunci tilt 20° ke
   backstop; kamera berada di antara pelat.
4. Pasang **6 stand-off M2×25** (mur di kedua ujung) pada posisi (16,±6), (−17,±14),
   (−18,5,±5).
5. Pasang pelat atas di atas stand-off (baut M2 dari atas ke stand-off).
6. Baterai 3S/4S 450–650 mAh di atas pelat atas, ikat 2 strap lewat slot 21×2,6.
7. Putar prop dengan tangan — bilah tidak boleh menyentuh post, lensa, atau stand-off
   (margin desain 7,0 / 6,2 / 13,0 mm).

**Elektronik:** sama dengan F3-ABS (AIO FC 20×20, motor 1404/1504, prop 3", kamera
19×19, baterai 3S/4S 450–650 mAh).

---

## 7. Reproduksi

```bash
python3 scripts/geometry_v2.py    # cetak parameter, massa, validasi
python3 scripts/analysis_v2.py    # simulasi + sapuan → data/analysis_v2.json
python3 scripts/render_v2.py      # 8 gambar JPG → design/v2_*.jpg
python3 scripts/export_v2.py      # STL → design/F3-V2_bottom.stl & F3-V2_top.stl
```

Contoh modifikasi:

- Motor 12×12: `motor_patterns = [9.0, 12.0]` (pad otomatis melebar).
- Versi lebih ringan: `top_t = 1.6`, `wall_h = 5.5` (lihat kurva sapuan).
- Versi lebih bantalan: `base_t = 3.0`, `wall_h = 7.0` (+1,7 g, σ 5,0 MPa).
- Wheelbase lain: `wheelbase = 145` — periksa ulang `validation` (jarak bilah–kamera!).

---

## 8. Batasan

- Sama dengan F3-ABS: model balok 1D (bukan FEM 3D), faktor keamanan dipilih
  konservatif; anisotropi lapisan FDM tidak dimodelkan eksplisit.
- Massa cetak 23,4 g ± 5% (seam, brim, variasi ekstrusi) + 6 stand-off logam ±2,1 g →
  rakitan ±25,5 g — lebih berat 7,5 g dari F3-ABS; pilih V2 untuk **gaya & kekuatan**,
  F3-ABS untuk **massa minimum**.
- Jarak lateral kamera–prong hanya 0,7 mm: pastikan kamera benar 19×19 (bukan 20 mm),
  dan cetak pelat atas tanpa elephant-foot berlebih (elephant-foot = kurangi brim/oversize
  ekstrusi di layer pertama pelat atas).
- Stand-off M2×25 = jarak bersih pelat 25 mm; baut stand-off harus M2×25 (ulir masuk
  kedua pelat) atau M2×(25+2,8) + mur.
- Mesh STL kedua pelat adalah prisma terpisah (bukan satu manifold); slicer modern
  menanganinya sebagai union — gunakan *repair/make solid* bila diminta.

---

## 9. Galeri

| File | Isi |
|---|---|
| `design/v2_01_iso_assembly.jpg` | Rakitan isometrik penuh |
| `design/v2_02_iso_bawah.jpg` | Tampak bawah (alas cetak rata) |
| `design/v2_03_bottom_dimensions.jpg` | Pelat bawah + dimensi |
| `design/v2_04_top_plate.jpg` | Pelat atas + dimensi |
| `design/v2_05_sections.jpg` | Penampang saluran + kurva I(s) |
| `design/v2_06_exploded.jpg` | Rakitan terpisah (pelat–stand-off–pelat) |
| `design/v2_07_simulation.jpg` | Grafik simulasi & sapuan |
| `design/v2_08_front_side.jpg` | Tampak depan & samping (elevasi) |
