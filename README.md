# F3-ABS & F3-V2 — Frame Drone 3 Inci True-X, Cetak 3D ABS

Dua varian frame drone FPV **3 inci** yang dioptimalkan untuk **cetak 3D FDM bahan ABS**:

- **F3-ABS** — satu lembar, *paling ringan* (18,03 g), minimalis kokoh (pelat + rusuk T).
- **F3-V2** — *varian futuristik dua pelat* (bottom + top plate) disambung **6 stand-off
  M2×25**, lengan bersisi guard saluran U, kamera di antara pelat, baterai di atas
  (23,40 g cetak — lebih kuat: SF 4,8 vs 3,4).

Keduanya dirancang parametrik (Python), disimulasikan dengan model balok kantilever,
dirender menjadi gambar teknik (JPG), dan diekspor menjadi STL siap slicer.

| Ringkasan | Nilai |
|---|---|
| Kelas | 3 inci FPV freestyle / toothpick, True-X |
| Wheelbase | **150 mm** diagonal (True-X 45°) |
| Material | ABS FDM (ρ 1.04 g/cm³) |
| Massa frame | **18.03 g** @ 100% infill (tanpa baut & elektronik) |
| Ukuran luar | 124.5 × 124.5 mm, tinggi maks 29.2 mm |
| Prop | 3 inci (76.2 mm), 4× |
| Motor | 1404 / 1504, pola 9×9 mm M2 (opsional 12×12) |
| FC / stack | 20×20 & 25.5×25.5 mm M2 (dua pola sekaligus) |
| Kamera | micro 19×19 mm, tilt 20° |
| Baterai | 3S/4S 450–650 mAh, strap lebar di punggung pelat tengah |
| Cetak | 1 lembar, tanpa support, PETG/ABS, nozzle 0.4 mm, layer 0.2 mm |
| **Varian F3-V2** | dua pelat + 6 stand-off M2×25, guard sisi saluran U, 23,40 g cetak → [docs/DESIGN_V2.md](docs/DESIGN_V2.md) |

![Isometrik atas](design/01_iso_atas.jpg)

---

## 1. Daftar isi

- [2. Konsep desain & alasan tiap ukuran](#2-konsep-desain--alasan-tiap-ukuran)
- [3. Simulasi ukuran (hasil)](#3-simulasi-ukuran-hasil)
- [4. Gambar teknik (JPG)](#4-gambar-teknik-jpg)
- [5. Spesifikasi lengkap & tabel fitur](#5-spesifikasi-lengkap--tabel-fitur)
- [6. Panduan cetak ABS](#6-panduan-cetak-abs)
- [7. Perakitan & daftar komponen](#7-perakitan--daftar-komponen)
- [8. Reproduksi / ubah ukuran](#8-reproduksi--ubah-ukuran)
- [9. Batasan & catatan rekayasa](#9-batasan--catatan-rekayasa)
- [10. Varian F3-V2 — dua pelat + stand-off M2×25](#10-varian-f3-v2--dua-pelat--stand-off-m225)

---

## 2. Konsep desain & alasan tiap ukuran

Filosofi frame ini: **jangan menambah bahan di tempat yang tidak dibebani**. Pada frame
3 inci, beban dominan adalah **lentur lengan ke atas** (dorong motor + impak mendarat/crash).
Lentur jauh lebih efisien dilawan dengan menambah **tinggi penampang** (I ∝ h³) daripada
menambah tebal (I ∝ t) atau lebar. Karena itu:

1. **Pelat lengan tipis (2.8 mm) + rusuk T-beam 3.6 × 6.0 mm di atasnya.**
   Ini balok T sejati: pelat menahan tarik, rusuk menahan tekan. Inersia lentur lengan
   melonjak dari **~16 mm⁴ (pelat 2.8 mm datar) menjadi ~330 mm⁴** — **±20× lebih kaku** — hanya
   dengan tambahan massa **2.79 g** untuk keempat rusuk.
2. **Kantong massa (pocket) 1.4 mm di sisi ATAS pelat.** Bagian pelat yang tidak dibebani
   dikurangi 1.4 mm dari sisi atas; sisa 1.4 mm penuh di bawah dipertahankan sebagai
   lapisan tarik sekaligus **alas cetak rata tanpa support**. Penghematan **0.74 g**
   (luas kantong 505 mm²; ukuran kantong dibatasi otomatis oleh dinding tepi, lubang, dan
   rusuk).
3. **Permukaan bawah rata total.** Tidak ada overhang di z = 0 → adesi bed maksimum,
   tanpa brim, tanpa support.
4. **Lengan trapesium 13.5 → 9.4 mm, rusuk berhenti 11.4 mm sebelum pusat motor.**
   Momen lentur mengecil ke arah ujung, jadi lebar lengan ikut mengecil. Rusuk diputus
   sebelum pad motor supaya baut M2 tetap punya bidang duduk penuh (bearing kuat) dan
   pad tetap fleksibel sedikit terhadap torsi motor.
5. **Blok tengah tipis.** Pelat tengah 44×44 mm tebal 2.8 mm, ditambah **cincin boss FC
   31×31 mm** (tinggi total 4.0 mm, rongga tengah 17×17 mm) sebagai dudukan stack 20×20 /
   25.5×25.5 sekaligus menambah kekakuan puntir pusat tanpa massa berlebih.
6. **Kamera micro 19×19 di antara keempat cakram prop**, dipegang dua post 20.5 mm + dinding
   backstop miring 20° dengan gusset. Posisi ini memungkinkan **tilt 20° tanpa menyentuh
   sapuan bilah** (jarak bilah ke kamera/lensa = **6.2 mm**).
7. **Semua fitur non-struktural dibuat sebagai slot/lubang**, bukan tonjolan: 2 slot strap
   baterai, 2 slot zip-tie per lengan, 2 slot antena. Massa di mana-mana ditekan.

### Mengapa ukuran-ukuran itu yang "tepat"

Bagian ini adalah inti permintaan "simulasikan ukuran yang tepat". Setiap angka dipilih
berdasarkan kurva pada [bagian 3](#3-simulasi-ukuran-hasil).

| Parameter | Nilai dipilih | Alasan |
|---|---|---|
| Wheelbase diagonal | **150 mm** | Untuk prop 3" (76.2 mm) di konfigurasi True-X 45°, agar pusat motor bersebelahan berjarak 106.1 mm → **gap ujung bilah ±29.9 mm** (leganya jauh dari turbulensi). 140 mm lebih ringan 0.4 g tetapi gap tinggal ~20 mm & lengan makin pendek; 160 mm menambah defleksi 70%. 150 mm adalah kompromi baku kelas 3". |
| Radius pusat → motor | 75.0 mm | = wheelbase/2 (diagonal). |
| Tebal pelat lengan | **2.8 mm** | Dari sapuan t = 1.5–4.0 mm (gambar 07b): di bawah 2.5 mm defleksi impak 100 g > 0.85 mm dan frekuensi < 174 Hz (mendekati pita noise motor 80–150 Hz); di atas 3.0 mm massa naik cepat tanpa manfaat berarti. **2.8 mm** memberi σ impak 100 g = 8.8 MPa (SF 3.4 vs yield) dan frekuensi lentur 188 Hz dengan massa minimal. |
| Tinggi rusuk | **6.0 mm** (b = 3.6 mm) | Sapuan h = 0–8 mm (gambar 07c): tanpa rusuk, σ impak 100 g = 30.7 MPa (langsung patah) dan frekuensi 54 Hz. Pada h = 6 mm, σ turun ke 8.8 MPa (SF > 3 vs yield) dan frekuensi 188 Hz — titik "lutut" kurva: di atas 6 mm, tiap mm hanya menambah ±20 Hz dengan biaya +0.23 g/m dan tinggi frame bertambah. Lebar rusuk 3.6 mm = 3 jalur nozzle 0.4 mm (cukup untuk 2 dinding + isi). |
| Lebar lengan root | **13.5 mm** | Sapuan 10–18 mm hanya mengubah σ < 1 MPa dan massa +0.7 g; lengan sempit (9–10 mm) terlalu rapuh terhadap torsi/benturan samping dan getaran. 13.5 mm menyatu mulus dengan rusuk 3.6 mm dan memberi dinding kantong 2.5 mm. |
| Tebal pelat tengah | 2.8 mm (+ cincin 4.0 mm) | Baut FC M2 menembus `4.0 mm` ABS (bearing SF 18 pada impak 100 g). |
| Kantong | dalam 1.4 mm | Persis 1 lapisan penuh di atas lapisan bawah 1.4 mm (3–4 layer 0.2 mm); dinding tepi 2.5 mm dipertahankan; luas kantong 505 mm² → hemat 0.74 g (masih ada ruang menambah kantong manual di area pelat tengah yang sempit). |
| Tilt kamera | 20° | Standar FPV; dipilih bersama panjang post 20.5 mm dan posisi engsel (X 29, Z 17) agar kamera + lensa tidak menyentuh sapuan prop (jarak 6.2 mm) dan tidak menyentuh tanah (titik terendah kamera z = 4.8 mm). |

---

## 3. Simulasi ukuran (hasil)

Model: **balok kantilever bertingkat** sepanjang sumbu lengan (pelat lengan + rusuk T-beam),
dengan properti penampang dihitung analitis di tiap titik (A, I, Z atas/bawah). Metode dan
asumsi lengkap ada di [`docs/DESIGN_DETAIL.md`](docs/DESIGN_DETAIL.md).

**Asumsi material ABS FDM (konservatif):** E = 2000 MPa, G = 770 MPa, ρ = 1.04 g/cm³,
σ_yield = 30 MPa, batas aman statis 15 MPa (SF 2), batas lelah 7 MPa, bearing 25 MPa.

**Beban:**

- Dorong maks 1 motor: 320 g (1404/1504 + prop 3") → **2.57 MPa**, defleksi **0.21 mm**.
- Impak 30 g (hard landing, motor+prop di ujung + ⅓ massa lengan): **2.63 MPa**, SF yield **11.4×**.
- Impak 100 g (crash 1 ujung lengan): **8.77 MPa**, SF yield **3.4×**, defleksi **0.72 mm** (0.88°).
- Frekuensi lentur lengan / mode roll-pitch: **188 Hz**; estimasi yaw (torsi): **~51 Hz**.
- Tekuk lokal rusuk: σ_kritis 360 MPa (SF 41). Bearing baut motor M2: 1.0 MPa (SF 26); FC M2: 1.4 MPa (SF 18).

**Perbandingan dengan pelat datar tanpa rusuk (massa hampir sama):**

| Konfigurasi | Massa | σ impak 100 g | Defleksi impak | Frekuensi |
|---|---|---|---|---|
| Pelat datar 2.8 mm, tanpa rusuk, tanpa kantong | 15.25 g | **30.7 MPa (≈ yield, patah)** | 8.64 mm | 54 Hz |
| **F3-ABS (pelat 2.8 mm + rusuk 3.6×6.0 + kantong)** | **18.03 g** | **8.8 MPa** | **0.72 mm** | **188 Hz** |
| Pelat datar 4.0 mm (dengan kantong, tanpa rusuk) | 20.63 g | 15.5 MPa | 3.04 mm | 92 Hz |

**Intinya: menambah 2.8 g rusuk T-beam (dan menghemat 0.74 g lewat kantong) membuat frame
2.2× lebih kuat, 12× lebih kaku, dan 3.5× lebih tinggi frekuensinya dibanding pelat datar
setebal sama — bahkan mengalahkan pelat datar 4.0 mm yang 2.6 g lebih berat.** Inilah
"minimalis tapi kokoh": kekakuan datang dari bentuk penampang (T-beam), bukan dari massa.

Ringkasan lengkap hasil simulasi: [`docs/simulation_log.txt`](docs/simulation_log.txt),
data mentah: [`data/analysis.json`](data/analysis.json).

### Validasi prop 3"

| Cek | Hasil |
|---|---|
| Wheelbase diagonal (True-X 45°) | 150 mm |
| Pusat motor bersebelahan | 106.1 mm |
| **Gap ujung bilah bersebelahan** | **29.9 mm** |
| Radius luar cakram prop | 113.1 mm |
| Radius luar frame (sudut pad) | 62.2 mm → seluruh frame di dalam cakram prop |
| Jarak bilah → badan tengah | 8.7 mm |
| **Jarak bilah → kamera/post (termasuk lensa)** | **6.2 mm** |
| Bidang putar prop di atas pad | 13.0 mm (z = 15.8 dari bed) |
| Bidang putar prop di atas rusuk tertinggi | 7.0 mm |
| Pad motor di dalam cakram prop | Ya (84.2 < 113.1 mm) |
| Tinggi maks kamera/backstop di atas bed | 29.2 mm; titik terendah kamera 4.8 mm |

---

## 4. Gambar teknik (JPG)

Semua gambar ada di folder [`design/`](design/) (skala gambar: satuan mm, grid 10 mm):

| File | Isi |
|---|---|
| [`01_iso_atas.jpg`](design/01_iso_atas.jpg) | Isometrik atas (tampilan solid) |
| [`02_iso_bawah.jpg`](design/02_iso_bawah.jpg) | Isometrik bawah (permukaan cetak rata) |
| [`02b_iso_assembly.jpg`](design/02b_iso_assembly.jpg) | Isometrik + motor/prop/kamera/baterai (referensi) |
| [`03_top_dimensions.jpg`](design/03_top_dimensions.jpg) | **Tampak atas + dimensi utama** |
| [`04_cross_sections.jpg`](design/04_cross_sections.jpg) | **Penampang A–A (memanjang lengan) & B–B (melintang), kurva I(s)** |
| [`05_bottom_dimensions.jpg`](design/05_bottom_dimensions.jpg) | **Tampak bawah: lubang & slot** |
| [`06_exploded_layout.jpg`](design/06_exploded_layout.jpg) | Tata letak komponen + checklist validasi prop 3" |
| [`07_simulation.jpg`](design/07_simulation.jpg) | **Grafik simulasi: massa, tebal pelat, tinggi rusuk, tegangan** |
| [`08_front_side.jpg`](design/08_front_side.jpg) | Tampak depan & samping (elevasi, tinggi z) |
| [`F3-ABS_frame.stl`](design/F3-ABS_frame.stl) | Mesh STL siap slicer (mm, z = 0 di bed) |

---

## 5. Spesifikasi lengkap & tabel fitur

### 5.1 Dimensi utama

| Bagian | Ukuran |
|---|---|
| Wheelbase diagonal | 150.0 mm (True-X, sudut lengan 45.0°) |
| Jarak pusat motor bersebelahan | 106.1 mm |
| Radius pusat → sumbu motor | 75.0 mm |
| Bounding box frame | 124.5 × 124.5 mm |
| Tinggi maks | 29.2 mm (puncak backstop kamera) |
| Tebal pelat lengan / pad | 2.8 mm |
| Tebal pelat tengah | 2.8 mm + cincin boss FC sampai z = 4.0 mm |
| Lebar lengan | 13.5 mm di root (s = 10) → 9.4 mm di ujung (s = 67) |
| Rusuk T-beam | lebar 3.6 × tinggi 6.0 mm, dari s = 25.5 … 63.0 mm, chamfer 3.0 mm di kedua ujung |
| Kantong massa | dalam 1.4 mm; dinding tepi 2.5 mm; luas 505 mm² → hemat 707 mm³ (0.74 g) |

### 5.2 Lubang & slot

| Fitur | Jumlah | Ukuran | Catatan |
|---|---|---|---|
| Lubang motor | 4 × 4 | Ø2.4 mm, pola **9×9 mm** | M2; pad bulat Ø18.4 mm; baris `motor_patterns` bisa diubah ke `[9, 12]` untuk mendukung 12×12 sekaligus (pad otomatis membesar ke Ø22.4) |
| Lubang FC | 4 + 4 | Ø2.4 mm, pola **20×20** dan **25.5×25.5** | M2, menembus cincin boss 4.0 mm; kedua pola tersedia bersamaan |
| Slot strap baterai | 2 | 22.0 × 2.6 mm | Y = ±17.5 mm, menembus pelat tengah; untuk strap hingga 20 mm |
| Slot zip-tie lengan | 2 / lengan | 4.5 × 1.8 mm | s = 54 dan 60 mm dari pusat — kabel motor + pengikat |
| Slot antena | 2 | 4.0 × 1.8 mm | X = −20 … −16 mm, Y = ±5 mm |
| Engsel kamera | 1 / post | Ø2.4 mm | di X = 29 mm, Z = 17 mm |

### 5.3 Modul kamera

- Kamera micro **19×19 mm** (mis. Caddx Ratel/Ant, RunCam Micro, kamera AIO 19×19 ringan).
- Dua post di X 22.0–34.5 mm, Y ±9.5…±12.3 mm, tinggi 20.5 mm.
- Backstop miring **20°** dari vertikal, tebal 2.4 mm, lebar 14 mm, dengan gusset segitiga 5×7 mm.
- Kamera dimiringkan dengan hidung naik 20° (sumbu optik ke atas), dudukan engsel M2 + sekrup
  ke backstop. Titik terendah kamera z = 4.8 mm → bebas tanah saat take-off/landing.
- Ujung lensa terjauh X = 47.3 mm dari pusat; jarak ke cakram prop 3" = **6.2 mm**.

### 5.4 Massa

| Komponen | Volume (mm³) | Massa ABS (g) | % |
|---|---|---|---|
| Pelat lengan + pad + pelat tengah (sudah termasuk kantong) | 11 472 | 11.93 | 66.2 |
| Cincin boss FC | 761 | 0.79 | 4.4 |
| Rusuk T-beam (4×) | 2 678 | 2.79 | 15.4 |
| Post kamera (2×) | 1 410 | 1.47 | 8.1 |
| Backstop + gusset | 1 016 | 1.06 | 5.9 |
| **Total** | **17 338** | **18.03** | 100 |

Massa per lengan (pelat+pad+rusuk, di luar badan tengah) = **2.70 g**.
Volume mesh STL = 17 080 mm³ (selisih 1.5% karena triangulasi lubang kecil) → massa ±17.8 g.

---

## 6. Panduan cetak ABS

- **Orientasi**: cetak sesuai desain — **z = 0 adalah permukaan bed**, permukaan bawah rata.
  Semua fitur tumbuh dari bed; **tanpa support** (tidak ada overhang > 45°; backstop miring
  20° dari vertikal = 70° dari horizontal, aman; gusset 45–70°).
- **Nozzle** 0.4 mm, **layer** 0.2 mm, **lebar garis** 0.42 mm, **dinding** 3–4 (≥1.2 mm).
- **Infill**: disarankan **100%** agar massa & kekakuan sesuai simulasi (18 g); alternatif
  **40% gyroid + 4 dinding** memberi frame ±10–15% lebih ringan dengan kekakuan sedikit
  lebih rendah (pada bagian setipis ini, dinding 4 garis sudah mengisi sebagian besar
  penampang). Jangan < 30%: lapisan pelat hanya 1.4 mm (7 layer), nyaris seluruhnya dinding.
- **Suhu**: nozzle 240–250 °C, bed 95–105 °C, ruang tertutup (enclosure) sangat dianjurkan,
  kipas part 0–20%. **Brim 5 mm** opsional untuk sudut lengan (bukan wajib karena alas rata).
- **Orientasi serat/lapisan**: lapisan Z vertikal. Titik kritis lentur ada di **root lengan**
  (s = 28 mm) — di sana lapisan Z bekerja sebagai tarik/tekan. Karena itu pelat dibuat 2 lapis
  penuh (1.4 + 1.4 mm) di bawah rusuk yang menyatu ke pelat; hindari seam/Z-hop di root lengan
  (set `seam position = back` atau `aligned` di luar lengan).
- **Post-processing**: ream lubang M2 dengan bor 2.0 mm (jangan 2.4 → baut M2 longgar);
  M2 akan masuk dengan sedikit torsi. Untuk pemakaian berat, pasang **heat-set insert M2**
  di pad motor bila ketebalan pad dinaikkan ke 3.5 mm.
- **Kekuatan per lapisan**: cek arah anisotropi — kekuatan tarik lapisan Z ABS FDM ~60–70%
  nilai X/Y; simulasi sudah memakai E dan σ yang diturunkan (konservatif).

---

## 7. Perakitan & daftar komponen

**Baut & pengikat (perkiraan):**

- 16× baut M2×5–6 (motor, ke pad 2.8 mm + 2 mm masuk motor) — gunakan **M2×6** max; ulir tidak
  boleh menyentuh lilitan stator.
- 8× baut M2 + mur/standoff untuk FC (pola 20×20 atau 25.5×25.5; baut menembus pelat tengah
  4.0 mm + stack).
- 2× baut M2×10 + mur untuk engsel kamera (menembus 2 post + kamera), 2× baut M2×8 untuk
  mengunci kamera ke backstop.
- 2× strap baterai 15–20 × 200 mm.
- 4–8× zip-tie 1.8–2.5 mm untuk kabel motor.
- 1× pelat/busa anti-slip tipis di bawah baterai (opsional).

**Urutan rakit:**

1. Pasang 4 motor 1404/1504 dari bawah pad (kepala baut di bawah, mur/benang masuk motor).
   Kabel motor diarahkan ke dalam melalui celah antara rusuk dan dinding.
2. Ikat kabel ke slot zip-tie s = 54/60 mm, solder ke ESC AIO.
3. Pasang stack FC AIO 20×20 atau 25.5×25.5 ke cincin boss dengan 4 baut M2; perhatikan
   orientasi panah FC ke depan (+X pada gambar).
4. Rakit kamera 19×19 di antara post: masukkan baut engsel M2 di X 29, Z 17; atur tilt 20°
   dengan mengencangkan sekrup ke backstop.
5. Tempelkan strap baterai lewat dua slot 22×2.6 mm, letakkan baterai 3S/4S 450–650 mAh di
   atas cincin boss FC.
6. Pasang antena (zip-tie ke slot antena di belakang) — jauhkan ujung antena dari bilah.
7. Cek jarak bilah: putar prop dengan tangan; tidak boleh menyentuh post kamera, lensa, atau
   rusuk (jarak desain 6.2 mm ke kamera, 7.0 mm ke rusuk).

**Elektronik yang cocok:** AIO FC+ESC 20×20 (mis. 2S–4S 20 A kelas toothpick), motor 1404
3800–4600 KV atau 1504 3600–3900 KV, prop 3" (3016/3020/3030), kamera 19×19, VTX analog atau
digital ringan, baterai 3S/4S 450–650 mAh.

---

## 8. Reproduksi / ubah ukuran

Semua angka berasal dari satu set parameter di [`scripts/geometry.py`](scripts/geometry.py)
(`default_params()`), sehingga Anda bisa mengubah ukuran dan mendapatkan ulang simulasi + gambar.

```bash
# 1) simulasi struktur & sapuan ukuran -> data/analysis.json
python3 scripts/analysis.py

# 2) gambar teknik JPG -> design/*.jpg   (butuh matplotlib, numpy, shapely, scipy)
python3 scripts/render.py

# 3) ekspor STL siap slicer -> design/F3-ABS_frame.stl
python3 scripts/export_stl.py
```

Dependensi: `numpy scipy shapely matplotlib` (Python 3.10+).

**Contoh mengubah parameter** (edit `default_params()` atau lewat `copy.deepcopy`):

- Ganti wheelbase: `params["wheelbase"] = 155` → gambar ulang; validasi prop dihitung otomatis.
- Dukung motor 12×12: `params["motor_patterns"] = [9.0, 12.0]` (pad otomatis Ø22.4 mm).
- Frame versi "ultra ringan": `pocket_depth = 1.6`, `base_t = 2.6`, `rib_h = 5.5` (lihat kurva 07b/07c).
- Frame versi "kasar/crash-proof": `base_t = 3.0`, `rib_h = 6.5`.

---

## 9. Batasan & catatan rekayasa

- **Ini model balok 1D, bukan FEM 3D.** Penampang dihitung eksak (A, I, Z) tetapi efek
  konsentrasi tegangan di sudut root lengan, torsi lokal, dan anisoptropi lapisan FDM
  disederhanakan; faktor keamanan dipilih konservatif (SF ≥ 3 vs yield pada impak 100 g).
- **ABS FDM bukan carbon fiber.** Kekakuan spesifik ABS ~2 GPa / 1.04 g/cm³ jauh di bawah CF
  (~70 GPa / 1.5 g/cm³). Frame 18 g ini kaku untuk terbang normal (frekuensi 188 Hz, terpisah
  dari pita getaran motor), tetapi crash kecepatan tinggi tetap dapat mematahkan lengan di
  root — itulah trade-off "minimalis". Jika ingin lebih tahan crash, naikkan `base_t` ke
  3.0 mm (`+1.15 g`).
- **Kompatibilitas motor** dicek untuk 1404/1504 pola 9×9 M2 (dua lubang diagonal yang umum).
  Selalu ukur ulang pola motor Anda sebelum mencetak; bila 12×12, set `motor_patterns`.
- **Kamera 19×19** diasumsikan berukuran kotak 19 mm dengan lensa menonjol 10 mm; jika kamera
  Anda lebih tebal/panjang, sesuaikan `cam_half`, `cam_post_x1`, dan `lens_protrusion`.
- **Baterai** diasumsikan ≤ 55×23×18 mm (450–650 mAh 3S/4S). Baterai lebih panjang tetap bisa
  diikat karena strap dapat digeser di slot 22 mm, tetapi pusat massa bergeser ke belakang.
- **STL** dibuat dari triangulasi 2D. Volume mesh 17 080 mm³ vs geometri 17 338 mm³ (selisih
  1.5% dari aproksimasi lubang kecil). Lubang Ø2.4 mm bisa menyempit karena segmen poligon —
  ream dengan bor 2.0–2.1 mm sebelum merakit. Mesh tersusun dari beberapa komponen yang
  saling menembus (bukan satu manifold tunggal); slicer modern (Cura/PrusaSlicer/Orca)
  menanganinya sebagai union, tetapi jika slicer mengeluh non-manifold, jalankan
  *Mesh: repair / make solid* terlebih dahulu.
- **Perkiraan massa** 18.03 g mengasumsikan 100% infill tanpa dukungan/brim. Cetak nyata bisa
  ±5% lebih berat karena seam, brim, dan variasi ekstrusi.

---

## 10. Varian F3-V2 — dua pelat + stand-off M2×25

Varian **futuristik** dengan arsitektur frame freestyle modern: **bottom plate** utuh
(badan oktagon fasat, lengan bersudut, pad menunjuk) + **top plate** strip dengan garpu
depan untuk kamera, disambung **6 stand-off M2×25 mm**. Lengan memakai **guard sisi dua
dinding** (saluran U 2,8×6,0 mm) — I ≈ 424 mm⁴ (22× pelat datar) — kamera micro 19×19
tilt 20° **di antara pelat**, baterai **di atas pelat atas** (2 slot strap).

![Rakitan F3-V2](design/v2_01_iso_assembly.jpg)

| | F3-ABS | **F3-V2** |
|---|---|---|
| Massa cetak | **18,03 g** | 23,40 g (+ stand-off ±2,1 g) |
| σ impak 100 g | 8,77 MPa (SF 3,4) | **6,22 MPa (SF 4,8)** |
| Frekuensi lentur | 188 Hz | 165 Hz (yaw 82 Hz) |
| Cetak | 1 lembar | 2 lembar + 6 stand-off M2×25 |
| Gaya | minimalis | futuristik fasat, dua pelat |

Hasil sapuan ukuran, validasi antar-komponen, panduan cetak & perakitan V2:
**[`docs/DESIGN_V2.md`](docs/DESIGN_V2.md)** · log: [`docs/simulation_log_v2.txt`](docs/simulation_log_v2.txt)

**Gambar V2** (`design/`): [01 rakitan](design/v2_01_iso_assembly.jpg) ·
[02 tampak bawah](design/v2_02_iso_bawah.jpg) ·
[03 pelat bawah](design/v2_03_bottom_dimensions.jpg) ·
[04 pelat atas](design/v2_04_top_plate.jpg) ·
[05 penampang](design/v2_05_sections.jpg) ·
[06 exploded](design/v2_06_exploded.jpg) ·
[07 simulasi](design/v2_07_simulation.jpg) ·
[08 elevasi](design/v2_08_front_side.jpg)

**STL V2**: `design/F3-V2_bottom.stl` (13 620 segitiga) · `design/F3-V2_top.stl`
(2 418 segitiga); volume mesh 22 600 mm³ → 23,50 g vs geometri 23,40 g.

**Reproduksi V2:**

```bash
python3 scripts/geometry_v2.py   # parameter, massa, validasi
python3 scripts/analysis_v2.py   # simulasi + sapuan → data/analysis_v2.json
python3 scripts/render_v2.py     # 8 gambar JPG → design/v2_*.jpg
python3 scripts/export_v2.py     # STL → design/F3-V2_*.stl
```

---

### Lisensi & atribusi

Desain, simulasi, dan gambar di repositori ini dibuat khusus untuk proyek ini. Silakan
gunakan, modifikasi, dan cetak untuk keperluan pribadi maupun komersial.
