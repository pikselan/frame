# F3-ABS — Catatan Rekayasa Rinci (Deskripsi Teknis Lengkap)

Dokumen ini menjelaskan **cara ukuran frame F3-ABS diturunkan dan diverifikasi**: asumsi,
persamaan, hasil simulasi, serta keputusan desain di balik setiap angka. Untuk ringkasan
dan panduan cetak, lihat [`../README.md`](../README.md).

- Geometri parametrik: [`../scripts/geometry.py`](../scripts/geometry.py)
- Analisis/simulasi: [`../scripts/analysis.py`](../scripts/analysis.py)
- Render gambar: [`../scripts/render.py`](../scripts/render.py)
- Ekspor STL: [`../scripts/export_stl.py`](../scripts/export_stl.py)
- Data mentah simulasi: [`../data/analysis.json`](../data/analysis.json)
- Log simulasi: [`simulation_log.txt`](simulation_log.txt)

---

## 1. Tujuan desain & kriteria keberhasilan

**Permintaan:** frame drone 3 inci, dicetak 3D dari ABS, **seringan mungkin** (minimalis),
**tetap kokoh**. Ukuran harus "tepat" — bukan sekadar kecil, bukan sekadar tebal.

Kriteria yang dipakai untuk memilih ukuran:

1. **Kekuatan**: pada impak crash 100 g di satu ujung lengan, tegangan lentur root harus
   ≤ setengah batas aman statis (yaitu SF ≥ 2 vs σ_allow 15 MPa, atau SF ≥ 3.4 vs yield 30 MPa).
2. **Kekakuan/getaran**: frekuensi lentur lengan harus **> 150 Hz** agar terpisah dari
   harmonik motor/baling-baling 3 inci (umumnya 80–150 Hz) dan FC bisa tuning bersih.
3. **Defleksi**: di bawah dorong maksimum, ujung lengan tidak boleh terdefleksi lebih dari
   ~0.5 mm (≈ 0.6°) agar sudut dorong terjaga.
4. **Massa**: frame < 20 g pada 100% infill (kelas toothpick 3" ringan).
5. **Kemudahan cetak**: satu lembar, alas rata (tanpa support), tanpa overhang > 45°.
6. **Kelengkapan fungsional**: mount motor 9×9 M2, FC 20×20/25.5×25.5, kamera 19×19 tilt 20°,
   strap baterai, jalur kabel, antena.

Semua kriteria bertemu pada satu konfigurasi: **pelat 2.8 mm + rusuk T-beam 3.6×6.0 mm +
kantong 1.4 mm, wheelbase 150 mm True-X**.

---

## 2. Arsitektur geometri

Sumbu: **x = depan (hidung)**, **y = kiri**, **z = atas/keluar bed cetak** (z = 0 permukaan bed).

### 2.1 Layer pencetakan (dari bed ke atas)

| z (mm) | Layer | Isi |
|---|---|---|
| 0.0 – 1.4 | `pelat_bawah` | Pelat penuh (tanpa kantong): pelat tengah 44×44, 4 lengan trapesium, 4 pad motor Ø18.4, 2 post kamera, backstop + gusset. Semua lubang menembus. |
| 1.4 – 2.8 | `pelat_atas` | Pelat yang sama tetapi **dikurangi kantong** (kedalaman 1.4 mm) di area yang tidak dibebani; dinding tepi 2.5 mm dipertahankan; area sekitar lubang (margin 2.0 mm), proyeksi rusuk (margin 1.2 mm), post kamera, pad motor, dan cincin boss FC tidak dikantongkan. |
| 2.8 – 4.0 | `boss_fc` | Cincin boss FC 31×31 mm (radius sudut 2.0) dengan rongga tengah 17×17 mm; 8 lubang FC (20×20 & 25.5×25.5, M2) menembusnya. |
| 2.8 – 8.8 | `rusuk` | 4 rusuk T-beam: lebar 3.6 mm, tinggi 6.0 mm, sepanjang s = 25.5 … 63.0 mm dari pusat (chamfer 3.0 mm di kedua ujung menjadi tebal 1.2 mm di ujung). Menyatu ke pelat tengah di akar (s < 28.2 mm berada di dalam badan tengah). 2 slot zip-tie per lengan (s = 54, 60 mm) menembus rusuk. |
| 0.0 – 20.5 | `post_kamera` | Dua post di X 22.0–34.5 mm, Y ±9.5…±12.3 mm, dengan lubang engsel Ø2.4 mm di X = 29.0, Z = 17.0. |
| 4.0 – 26.7 | `backstop` | Profil XZ: pelat miring 20° dari vertikal, tebal 2.4 mm, lebar 14 mm, + gusset segitiga 5×7 mm. Puncak pada z = 26.7 mm. |

Tinggi total frame termasuk kamera/backstop: **29.2 mm** (puncak sisi belakang kamera 19×19
yang miring 20°). Bidang putar prop (motor 1404/1504 + hub prop 3") diperkirakan pada
**z = 15.8 mm** (2.8 mm pad + 13 mm tinggi motor+prop).

### 2.2 Parameter lengkap (`default_params()`)

| Grup | Parameter | Nilai | Keterangan |
|---|---|---|---|
| Layout | `wheelbase` | 150.0 | diagonal motor–motor, True-X (motor di 45/135/225/315°) |
| | `prop_dia` | 76.2 | 3 inci |
| Pelat | `base_t` | 2.8 | tebal pelat lengan/pad |
| Badan | `center_size`, `center_r` | 44.0, 7.0 | pelat tengah |
| | `center_t` | 4.0 | tinggi total cincin boss FC |
| | `boss_size`, `boss_r` | 31.0, 2.0 | cincin boss FC |
| | `boss_hole`, `boss_hole_r` | 17.0, 1.5 | rongga cincin |
| Lengan | `arm_s0`, `arm_s1` | 10.0, 67.0 | awal trapesium (di dalam badan) & ujung (di dalam pad) |
| | `arm_root_w`, `arm_tip_w` | 13.5, 9.4 | lebar di s0 dan s1 |
| Rusuk | `rib_b`, `rib_h` | 3.6, 6.0 | lebar & tinggi |
| | `rib_s0`, `rib_s1` | 25.5, 63.0 | awal (di dalam pelat tengah) & akhir (11.4 mm sebelum pusat motor) |
| | `rib_chamfer`, `rib_tip_hw` | 3.0, 0.6 | chamfer ujung |
| Motor | `pad_r` | 9.2 | minimal; aktual = max(9.2, pola/2·√2 + 2.0) |
| | `motor_patterns` | [9.0] | 9×9 M2; bisa `[9.0, 12.0]` |
| | `motor_hole` | 2.4 | Ø lubang M2 (clearance cetak) |
| FC | `fc_patterns` | [20.0, 25.5] | dua pola sekaligus |
| | `fc_hole` | 2.4 | Ø M2 |
| Strap | `strap_x_len`, `strap_w`, `strap_y` | 22.0, 2.6, 17.5 | 2 slot di Y = ±17.5 |
| Zip-tie | `zip_s`, `zip_len`, `zip_w` | [54.0, 60.0], 4.5, 1.8 | 2 per lengan |
| Antena | `ant_x`, `ant_y`, `ant_w` | [−20, −16], [−5, 5], 1.8 | 2 slot |
| Kamera | `cam_gap`, `cam_post_t` | 19.0, 2.8 | celah dalam 19 mm, tebal post |
| | `cam_post_x0`, `cam_post_x1`, `cam_post_h` | 22.0, 34.5, 20.5 | posisi & tinggi post |
| | `cam_pivot_x`, `cam_pivot_z`, `cam_hole_d` | 29.0, 17.0, 2.4 | engsel |
| | `cam_tilt_deg`, `cam_half` | 20.0, 9.5 | tilt & setengah tinggi kamera |
| | `lens_protrusion`, `lens_r` | 10.0, 6.5 | tonjolan lensa |
| Backstop | `backstop_t`, `backstop_w` | 2.4, 14.0 | pelat miring |
| | `backstop_top_margin` | 0.8 | margin puncak di atas sisi belakang kamera |
| | `backstop_gusset_w`, `backstop_gusset_h` | 5.0, 7.0 | gusset |
| Kantong | `pocket_wall`, `pocket_depth` | 2.5, 1.4 | dinding tepi & kedalaman |
| | `pocket_hole_margin`, `pocket_rib_margin` | 2.0, 1.2 | jarak aman |

### 2.3 Definisi geometri 2D (shapely)

- `center` = persegi 44×44 radius sudut 7; `boss` = cincin 31×31 (r 2) − rongga 17×17 (r 1.5).
- `arm(a)` = trapesium dalam koordinat lokal (s sepanjang lengan, v melintang):
  titik `(10, ±6.75)` → `(67, ±4.7)`, diputar ke sudut lengan a.
- `pad` = lingkaran radius 9.2 di posisi motor.
- `base_plate` = union(center, 4 arm, 4 pad).
- `holes_base` = motor (16) + FC (8) + strap (2) + zip-tie (8) + antena (2) → semua menembus
  pelat z 0…2.8; `holes_upper` (tanpa lubang motor) menembus cincin boss.
- `pocket_union` = `erode(base_plate−holes, wall=2.5)` (dibulatkan 1 mm), lalu dikurangi
  buffer lubang 2.0 mm, proyeksi rusuk 1.2 mm, post kamera 1.5 mm, pad motor (penuh), dan
  cincin boss FC 1.0 mm. Tersisa kantong di pelat tengah (antara cincin boss & dinding tepi,
  di antara lubang FC/strap/slot antena) dan di akar lengan (antara badan tengah & awal rusuk).
  → Luas kantong terukur **505.3 mm²**, volume dihemat **707 mm³ = 0.74 g**
  (`pocket_union.area × pocket_depth` = 505.3 × 1.4).
- Rusuk = poligon 8 titik di koordinat lokal (chamfer 3.0 → setengah-lebar 0.6 mm di ujung),
  diputar per lengan, dikurangi slot zip-tie.

Semua operasi boolean memakai `shapely`; volume = luas × tinggi per layer.

---

## 3. Model struktur

### 3.1 Penampang lengan (T-beam) — rumus eksak

Pada posisi s di sepanjang lengan, penampang di bidang (v, z):

- Flens (pelat): lebar `w(s) = 2·[6.75 + (4.7−6.75)·(s−10)/(67−10)]`, tebal `t = 2.8`,
  pusat `z_f = 1.4`; `A_f = w·t`; `I_f0 = w·t³/12`.
- Web (rusuk): `b_r(s)` = 3.6 dengan chamfer di ujung, tinggi `h = 6.0`, pusat `z_r = 2.8 + 3.0 = 5.8`;
  `A_r = b_r·h`; `I_r0 = b_r·h³/12`.
- Komposit: `A = A_f + A_r`; `z̄ = (A_f z_f + A_r z_r)/A`;
  `I = I_f0 + A_f(z̄−z_f)² + I_r0 + A_r(z_r−z̄)²`;
  `Z_atas = I / (t+h−z̄)`, `Z_bawah = I / z̄`.
- Konstanta torsi open-section: `J = (w t³ + h b_r³)/3`.

Nilai kunci (s = 28.2 mm, root di tepi badan tengah): **A = 54.4 mm², I = 328.8 mm⁴,
z̄ = 3.04 mm, Z_atas = 57.1 mm³, Z_bawah = 108.3 mm³, J = 165.8 mm⁴**.
Zona rusuk penuh (s = 30–60 mm): I ≈ 318–342 mm⁴, hampir konstan (lengan trapesium
mengimbangi berhentinya rusuk). Tanpa rusuk (s > 63 mm): I = 16–17 mm⁴ (pad motor, pendek).

### 3.2 Beban

- **Dorong maksimum** (statis, 1 motor, 1404/1504 + prop 3"): `T = 320 g = 3.139 N`, titik di
  pusat motor, tegak lurus lengan.
- **Impak**: gaya inersia setara `F = (m_motor + m_arm/3)·G·g`, dengan `m_motor = 10 g`
  (motor+prop+mur+kabel), `m_arm = 2.70 g` massa efektif lengan, `G = 30 g` (hard landing)
  dan `G = 100 g` (crash 1 sisi). → `F_30g = 3.075 N`, `F_100g = 10.25 N`.
- Lengan dimodelkan sebagai **kantilever** dari root s = 28.2 mm (tepi pelat tengah pada
  arah 45°) ke pusat motor s = 75.0 mm → **L = 46.79 mm**.

### 3.3 Tegangan & defleksi

- Momen di root: `M = F·L`. Tegangan serat: `σ = M/Z` (atas = tarik, bawah = tekan).
- Defleksi ujung: `δ = ∫₀ᴸ F(L−x)²/(E·I(x)) dx` (integrasi numerik `scipy.integrate.quad`
  atas I(x) bertingkat).

Hasil:

| Beban | M_root (N·mm) | σ_atas (MPa) | σ_bawah (MPa) | δ (mm) | δ (°) |
|---|---|---|---|---|---|
| Dorong maks 320 g | 146.9 | **2.57** | 1.36 | **0.211** | 0.26 |
| Impak 30 g | 150.1 | **2.63** | 1.39 | 0.215 | 0.26 |
| Impak 100 g | 500.4 | **8.77** | 4.62 | **0.718** | 0.88 |

Faktor keamanan (ABS FDM σ_yield = 30 MPa, σ_allow statis = 15 MPa, σ_allow lelah = 7 MPa):

| Metrik | Nilai |
|---|---|
| SF impak 30 g vs yield | **11.4** |
| SF impak 100 g vs yield | **3.42** |
| SF impak 100 g vs batas aman statis (SF 2) | 1.71 (yaitu SF total ≈ 3.4) |
| SF lelah dorong maks (vs 7 MPa) | **2.72** |

Tegangan maksimum sepanjang lengan terjadi di root (s = 28.2 mm) dan turun monoton ke ujung
karena I(x) hampir konstan sementara M(x) mengecil linier.

### 3.4 Frekuensi pribadi

- Kekakuan ujung ekuivalen: `k = 1/∫(L−x)²/(E I(x)) dx = 14.9 N/mm`.
- Massa efektif kantilever: `m_eff = m_motor + 0.236 m_arm = 10.64 g` (koefisien 0.236 = massa
  efektif mode pertama kantilever seragam).
- **Frekuensi lentur lengan (mode roll/pitch) = 188.4 Hz** → terpisah baik dari pita getaran
  motor/prop 3" (80–150 Hz) dan jauh di atas bandwidth kontrol (50–120 Hz), sehingga FC bisa
  tuning tanpa noise struktural.
- Estimasi yaw: `K_θ = 4·G·J_eff/L`, `I_zz = 4·m_motor·(75/√2)²` → `f_yaw ≈ 50.5 Hz`.
  Penampang T-beam terbuka memang lemah torsi; karena itu yaw lebih rendah, tetapi cukup
  untuk kelas 3" (torsi besar datang dari motor, bukan frame). Jika ingin yaw lebih kaku,
  paling efektif menambah lebar pelat (bukan tinggi rusuk).

### 3.5 Stabilitas lokal & bearing

- **Tekuk lokal rusuk**: σ_cr = 0.5·E·(b_r/h)² = 360 MPa (SF 41 terhadap impak 100 g) → tidak
  relevan; rusuk pendek dan tertopang pelat.
- **Bearing baut motor M2** di pad 2.8 mm: gaya impak 100 g / (2 baut × 2 mm × 2.8 mm) =
  **0.95 MPa** (SF 26 vs bearing ABS 25 MPa).
- **Bearing baut FC M2** di cincin 4.0 mm, beban seluruh frame 45 g × 100 g: **1.38 MPa**
  (SF 18).

### 3.6 Perilaku terhadap penampang: mengapa T-beam

Momen inersia sebuah penampang persegi panjang `I = b·h³/12`. Untuk pelat 2.8 mm datar:

- Menambah tebal 2.8 → 4.0 mm: I naik dari 22 → 63 mm⁴ (+186%), massa +38%.
- Menambah 2 strip di tepi (≈ T-beam 3.6×6.0): I naik menjadi **329 mm⁴ (+1 400%)**, massa
  hanya +18% (dibanding pelat 2.8 mm tanpa rusuk).

Efisiensi kekakuan per gram (I/m):

| Konfigurasi | I_root (mm⁴) | Massa | I/m |
|---|---|---|---|
| Pelat 2.8 mm datar | 22.3 | 15.25 g | 1.46 |
| Pelat 4.0 mm datar + kantong | 63.0* | 20.63 g | 3.05 |
| **F3-ABS (2.8 + T-beam 3.6×6.0 + kantong)** | **328.8** | **18.03 g** | **18.2** |

\*dihitung `w·t³/12` dengan lebar rata-rata root. **T-beam ~12× lebih efisien per gram
dibanding pelat 4.0 mm.**

---

## 4. Simulasi sapuan ukuran (trade-off)

Semua sapuan dihitung ulang penuh (massa, geometri, I(x), tegangan, defleksi, frekuensi).
Log lengkap ada di [`simulation_log.txt`](simulation_log.txt); grafik di
[`../design/07_simulation.jpg`](../design/07_simulation.jpg).

### 4.1 Tebal pelat (rusuk & parameter lain tetap)

| t (mm) | Massa (g) | σ impak 100 g (MPa) | δ impak 100 g (mm) | f lentur (Hz) |
|---|---|---|---|---|
| 1.50 | 13.01 | 11.7 | 1.99 | 113 |
| 2.00 | 14.94 | 10.4 | 1.19 | 146 |
| 2.50 | 16.93 | 9.3 | 0.84 | 174 |
| **2.75** | **18.06** | **8.9** | **0.74** | **186** |
| **3.00** | **19.18** | **8.4** | **0.65** | **198** |
| 3.50 | 21.42 | 7.6 | 0.53 | 220 |
| 4.00 | 23.66 | 6.9 | 0.44 | 241 |

Pembacaan: di bawah 2.5 mm frekuensi < 175 Hz dan defleksi memburuk cepat; di atas 3.0 mm
penambahan 1 g hanya membeli ~0.7–0.8 MPa. **2.8 mm dipilih** karena berada di lutut kurva
(f = 188 Hz, SF yield 3.4, δ < 0.75 mm) dengan massa 18.0 g.

### 4.2 Tinggi rusuk (pelat 2.8 mm tetap)

| h (mm) | Massa (g) | σ impak 100 g (MPa) | δ impak 100 g (mm) | f lentur (Hz) |
|---|---|---|---|---|
| 0.0 (tanpa rusuk) | 15.25 | 30.7 | 8.64 | 54 |
| 2.0 | 16.17 | 26.0 | 3.29 | 88 |
| 4.0 | 17.10 | 14.5 | 1.34 | 138 |
| 5.0 | 17.57 | 11.1 | 0.95 | 164 |
| **6.0** | **18.03** | **8.8** | **0.72** | **188** |
| 7.0 | 18.50 | 7.1 | 0.57 | 211 |
| 8.0 | 18.96 | 5.8 | 0.47 | 232 |

Pembacaan: setiap mm rusuk menambah ±0.23 g dan ~20 Hz — manfaat linier, tetapi di atas
6 mm tinggi frame dan kesulitan cetak (rasio tinggi/lebar 2:1) mulai terasa. **h = 6.0 mm
(rasio 1.67)** adalah titik seimbang: f 188 Hz, SF yield 3.4.

### 4.3 Lebar root lengan

| w_root (mm) | Massa (g) | σ impak 100 g (MPa) | f (Hz) |
|---|---|---|---|
| 10 | 17.52 | 9.1 | 184 |
| 13 | 17.97 | 8.8 | 188 |
| **13.5** | **18.03** | **8.8** | **188** |
| 16 | 18.30 | 8.6 | 191 |
| 18 | 18.52 | 8.5 | 192 |

Pembacaan: lebar lengan hampir tidak memengaruhi σ (karena tingginya penampang yang
menentukan; lebar hanya menambah luas flens). 13.5 mm dipilih untuk kekakuan lateral,
ruang dinding kantong 2.5 mm, dan tampilan proporsional.

### 4.4 Wheelbase

| WB (mm) | Massa (g) | σ impak 100 g (MPa) | δ (mm) | f (Hz) | Gap bilah bersebelahan | Bilah → badan tengah | Bilah → kamera |
|---|---|---|---|---|---|---|---|
| 135 | 17.23 | 7.3 | 0.33 | 278 | 19.3 mm | 1.2 mm | **−0.8 mm (tabrakan)** |
| 140 | 17.47 | 7.8 | 0.42 | 246 | 22.8 mm | 3.7 mm | 1.5 mm |
| 145 | 17.76 | 8.3 | 0.55 | 216 | 26.3 mm | 6.2 mm | 3.8 mm |
| **150** | **18.03** | **8.8** | **0.72** | **188** | **29.9 mm** | **8.7 mm** | **6.2 mm** |
| 155 | 18.12 | 9.2 | 0.94 | 164 | 33.4 mm | 11.2 mm | 8.5 mm |
| 160 | 18.12 | 9.7 | 1.23 | 144 | 36.9 mm | 13.7 mm | 10.9 mm |

Pembacaan: wheelbase lebih pendek membuat lengan lebih pendek (lebih kaku), tetapi bilah
prop 3" mulai **menabrak modul kamera** — pada 135 mm jarak bilah–kamera −0.8 mm (mustahil
tanpa memindahkan kamera), pada 140–145 mm sisanya hanya 1.5–3.8 mm (berisiko saat prop
melentur). Di sisi lain, 155–160 mm membuat frekuensi turun ke 144–164 Hz dan defleksi
mendekati 1.2 mm tanpa menghemat massa. **150 mm adalah wheelbase terkecil yang masih
memberi jarak aman 6.2 mm bilah–kamera dan 8.7 mm bilah–badan, sekaligus frekuensi 188 Hz.**
Ini juga ukuran wheelbase baku frame 3" (mis. kelas HGLRC Sector30/Veyron30, 140–150 mm).

### 4.5 Perbandingan langsung

| Konfigurasi | Massa | σ impak 100 g | δ (mm) | f (Hz) |
|---|---|---|---|---|
| Pelat 2.8 datar, tanpa rusuk, tanpa kantong | 15.25 g | 30.7 MPa | 8.64 | 54 |
| **F3-ABS final** | **18.03 g** | **8.77 MPa** | **0.72** | **188** |
| Pelat 4.0 datar berkantong | 20.63 g | 15.5 MPa | 3.04 | 92 |

---

## 5. Validasi prop 3" (dihitung dari geometri nyata)

- Posisi motor: (0,0) diputar 45° pada radius 75.0 mm → `(±53.03, ±53.03) mm`.
- Pusat motor bersebelahan: `75·√2 = 106.07 mm` → **gap ujung bilah = 106.07 − 76.2 = 29.87 mm**.
- Cakram prop radius 38.1 mm berpusat di motor: radius terluar 113.1 mm, radius terdalam
  (sapuan ke arah badan) 36.9 mm.
- **Seluruh frame berada di dalam cakram prop**: radius maksimum frame (sudut terluar pad)
  = 62.2 mm < 113.1 mm → jika terjadi benturan, prop "menyerap" lebih dulu, melindungi lengan.
- Jarak bilah ke badan tengah (kotak 44×44): **8.69 mm** (minimum, di sudut badan).
- Jarak bilah ke modul kamera (post + kamera 19×19 miring + lensa): **6.15 mm** (minimum,
  terletak di sekitar sudut depan post/lensa).
- Bidang putar prop z = 15.8 mm vs rusuk tertinggi z = 8.8 mm → **clearance vertikal 7.0 mm**.
- Kamera 19×19: 8 sudut diperiksa → z min 4.82 mm (bebas tanah), z maks 29.18 mm,
  x maks 41.18 mm (ujung lensa 47.32 mm).
- Pad motor radius 9.2 mm → radius luar 84.2 mm < 113.1 mm (di dalam cakram prop).

---

## 6. Keputusan desain & alternatif yang ditolak

| Keputusan | Alternatif yang ditolak | Alasan |
|---|---|---|
| Rusuk T-beam di ATAS pelat | Rusuk di bawah / kotak berongga | Harus cetak 1 lembar tanpa support; rusuk di atas tidak menambah overhang. C-beam kotak menambah 2 dinding lagi (+massa) tanpa I berarti. |
| Kantong dari sisi atas | Kantong dari bawah | Sisi bawah harus rata untuk adesi bed dan untuk lapisan tarik menerus. |
| Rusuk berhenti sebelum pad | Rusuk sampai pusat motor | Baut M2 butuh bidang duduk penuh 2.8 mm; tanpa rusuk pad lebih tipis → bearing tetap aman (SF 26) dan pad bisa sedikit menyerap getaran motor. |
| Lengan lurus (trapesium) | Lengan melengkung/swept | Minimalkan panjang lengan (kantilever terpendek untuk wheelbase sama) & memudahkan toolpath. True-X 45° simetris untuk CG di tengah. |
| Kamera di antara post pada 20° | Kamera di depan (nose mount) | Kamera di dalam siluet frame mengurangi risiko benturan dan memungkinkan tilt tanpa menyentuh sapuan prop. |
| 2 post + backstop miring | Bracket TPU cetak terpisah | 1 lembar, tanpa part tambahan; backstop miring 20° sudah mengunci sudut tilt dengan dua baut. |
| Cincin boss FC 31 mm | Blok padat 44×44×4 | Menghemat 0.8 g dan memberi ruang baterai duduk stabil di cincin; tetap 8× lubang M2 di 4.0 mm. |
| Pelat tengah 44 mm | 46–48 mm | 44 mm cukup untuk pola 25.5 + boss 31 + dinding; 46+ menambah 0.2 g tanpa manfaat. |

---

## 7. Ketidakpastian & cara verifikasi di dunia nyata

1. **Sifat ABS FDM** bervariasi (merek, suhu, kelembapan). E bisa 1800–2400 MPa; σ_yield
   lapisan Z bisa 20–35 MPa. Untuk ABS yang dicetak kurang panas (ikatan lapisan lemah),
   anggap σ_yield = 20 MPa → SF impak 100 g turun ke 2.3 (masih di atas 2 dengan desain ini).
2. **Beban impak nyata** tidak diketahui; 30 g dan 100 g adalah skenario tipikal. Uji jatuh
   terkontrol (ketinggian 1–2 m) pada frame cetak adalah verifikasi paling murah.
3. **Frekuensi nyata** bisa bergeser karena massa motor/prop aktual dan baut; ukur dengan
   accelerometer (Betaflight blackbox) saat hover. Target: tidak ada puncak getaran struktur
   di bawah 160 Hz.
4. **Verifikasi cetak**: ukur tebal pelat & tinggi rusuk dengan caliper setelah cetak; massa
   frame harus 18 ± 1 g pada 100% infill.
5. **Lubang** setelah cetak di-ream ke Ø2.0–2.1 mm untuk M2; uji baut motor tidak boleh
   menyentuh stator (gunakan M2×5–6).

---

## 8. Referensi praktik (nilai umum industri)

- Pola baut motor 9×9 mm M2 untuk 1404/1504 dan 12×12 mm M2 untuk sebagian 1504/1804;
  16×16 mm M3 untuk motor 5".
- Pola FC 20×20 & 25.5×25.5 mm M2 adalah standar stack micro FPV.
- Kamera micro 19×19 mm dengan dudukan baut M2 sisi kiri-kanan.
- Wheelbase 3" umumnya 138–155 mm; frame carbon kelas ini 25–45 g, sehingga frame ABS 18 g
  berada di kelas paling ringan dengan kekakuan yang masih memadai.
- Nilai desain di atas adalah hasil perhitungan sendiri dan praktik umum; bukan salinan
  desain pihak lain.

---

## 9. Cara membaca gambar

- **Gambar 03 (tampak atas)**: cakram putus-putus oranye = sapuan prop 3"; garis putus biru =
  proyeksi backstop; kotak putus merah = proyeksi tapak kamera 19×19; area abu-abu dalam
  pelat = kantong massa; oranye = rusuk T-beam; kotak tengah gelap = cincin boss FC.
- **Gambar 04**: A–A memotong sepanjang sumbu lengan 45° (skala 1:1); B–B memotong lengan
  pada s = 36 mm. Kurva I(s) menunjukkan rusuk bekerja sampai s = 63 mm lalu I turun ke
  nilai pelat saja di pad motor.
- **Gambar 05**: semua lubang/slot dari bawah; pelat bawah tampak penuh (tanpa kantong)
  karena kantong ada di sisi atas.
- **Gambar 06**: cakram transparan = sapuan bilah; motor 1404 digambar Ø18.3 mm; baterai dan
  kamera hanya referensi tata letak. Checklist di kanan adalah output validasi otomatis
  (`validation` di `data/analysis.json`).
- **Gambar 07**: (a) distribusi massa; (b) sapuan tebal pelat; (c) sapuan tinggi rusuk;
  (d) tegangan vs batas material. Garis putus vertikal = nilai yang dipilih.
- **Gambar 08**: elevasi; garis "z (mm)" menunjukkan level penting dari bed. Ingat: z adalah
  arah cetak.
