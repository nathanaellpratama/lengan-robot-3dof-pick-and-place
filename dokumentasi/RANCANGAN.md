# Rancangan sistem

Dokumen ini menjelaskan susunan sistem, rumus yang dipakai, dan alasan pilihannya. Angka hasil uji ada di [HASIL_EKSPERIMEN.md](HASIL_EKSPERIMEN.md); batasannya ada di [KETERBATASAN.md](KETERBATASAN.md).

- [1. Diagram blok](#1-diagram-blok)
- [2. Model lengan dan skala](#2-model-lengan-dan-skala)
- [3. Kinematika maju dan balik](#3-kinematika-maju-dan-balik)
- [4. Dinamika](#4-dinamika)
- [5. Pembangkit lintasan](#5-pembangkit-lintasan)
- [6. Kontroler sendi](#6-kontroler-sendi)
- [7. Penjadwal gain fuzzy](#7-penjadwal-gain-fuzzy)
- [8. Integrasi ros2_control, Gazebo, dan MoveIt 2](#8-integrasi-ros2_control-gazebo-dan-moveit-2)
- [9. Gripper dan konveyor](#9-gripper-dan-konveyor)
- [10. Panel kontrol](#10-panel-kontrol)

## 1. Diagram blok

```mermaid
flowchart LR
  subgraph PY["Python: perencanaan (di luar loop kontrol)"]
    T["Titik kerja<br/>(x, y, z)"] --> IK["IK analitik<br/>siku atas"]
    IK --> TR["Lintasan kuintik<br/>dengan via point"]
    TR --> V["Validasi tiap 1 ms:<br/>batas sendi, lantai, kolom,<br/>kecepatan, torsi"]
    P["Panel kontrol<br/>mesin keadaan"] --> TR
  end
  subgraph MV["MoveIt 2 (jalur kedua)"]
    M["Pilz PTP + TOTG"] --> J["Jembatan<br/>FollowJointTrajectory"]
  end
  subgraph GZ["Gazebo Harmonic, langkah 1 ms"]
    K["Kontroler sendi C++<br/>PID / PID-fuzzy + G(q)"] -- "torsi" --> R["Lengan 3-DOF"]
    R -- "q, q̇" --> K
    G["Plugin gripper dan konveyor"] --> R
  end
  V -- "JointTrajectory" --> K
  J -- "JointTrajectory" --> K
  P -- "jeda, lanjut, lampu" --> G
  K -- "log 1 kHz" --> C["CSV dan metrik"]
```

Loop kontrol satu sendi:

```mermaid
flowchart LR
  Q["q_r, q̇_r"] --> S(("−"))
  S -- "e, ė" --> GN["Penentu gain<br/>tetap atau fuzzy"]
  GN -- "Kp, Ki, Kd" --> PID["PID +<br/>anti-windup"]
  S --> PID
  PID --> A(("+"))
  GR["G(q)"] --> A
  A --> SAT["Saturasi<br/>±τ maks"] --> L["Lengan<br/>(Gazebo)"]
  L -- "q, q̇" --> S
  L -- "q" --> GR
```

Kotak "Penentu gain" adalah **satu-satunya** bagian yang berbeda antara PID dan PID-fuzzy. Referensi, G(q), anti-windup, saturasi, dan laju loop sama persis.

### Paket

| Paket | Isi |
|---|---|
| `lengan_description` | URDF/Xacro, mesh, sumber tunggal parameter skala (`config/skala.yaml`) |
| `lengan_kinematika` | FK, IK, Jacobian, dinamika, lintasan, validasi (tanpa ROS di modul intinya) |
| `lengan_gazebo` | dunia Gazebo dan `ros2_control` dengan antarmuka torsi |
| `lengan_kontroler` | plugin kontroler C++ (PID + G(q), gain tetap atau fuzzy) |
| `lengan_eksperimen` | skenario berulang, metrik, penyetelan, tabel fuzzy |
| `lengan_moveit_config`, `lengan_moveit` | konfigurasi MoveIt 2 dan jembatan ke kontroler sendiri |
| `lengan_gripper` | plugin dunia Gazebo: lekat/lepas objek dan gerak konveyor |
| `lengan_pnp` | misi pick and place, konveyor, produksi, runner panel, tampilan sel |
| `lengan_panel` | plugin panel kontrol di jendela Gazebo |

## 2. Model lengan dan skala

Tiga sendi putar: `joint1` memutar pangkal (sumbu tegak), `joint2` bahu, dan `joint3` siku. Yang dikendalikan hanya **posisi** ujung lengan, bukan orientasinya.

Ada dua ukuran dari satu sumber parameter, dipilih dengan variabel lingkungan `LENGAN_SKALA`:

| Besaran | Aturan | Skala 1 | Skala 4 |
|---|---|---|---|
| panjang L1 / L2 / L3 | × s | 0,10 / 0,20 / 0,15 m | 0,40 / 0,80 / 0,60 m |
| massa link | × s³ | 0,5 / 0,3 / 0,2 kg | 32 / 19,2 / 12,8 kg |
| redaman sendi B | × s^4,5 | 0,05 N·m·s/rad | 25,6 N·m·s/rad |
| batas torsi | keputusan desain | 5 N·m | 780 N·m |
| batas kecepatan sendi | keputusan desain | 3 rad/s | 1,4 rad/s |
| kubus objek | × s | sisi 0,03 m | sisi 0,12 m |
| beban uji utama | × s³ | 0 / 0,1 / 0,2 kg | 0 / 6,4 / 12,8 kg |

Batas sudut sendi: q1 ∈ [−π, π], q2 ∈ [−0,5; 2,6], q3 ∈ [−2,6; 2,6] rad. Pose awal (HOME) = (0; 0,5; −1,0) rad, dipilih karena tidak singular.

Skala 1 dipakai untuk membangun dan menguji kontroler (tahap 1–6). Skala 4 dipakai untuk misi pick and place, eksperimen beban, konveyor, dan panel.

## 3. Kinematika maju dan balik

**Parameter Denavit–Hartenberg (standar)**

| Sendi | θ | d | a | α |
|---|---|---|---|---|
| 1 | q1 | L1 | 0 | +π/2 |
| 2 | q2 | 0 | L2 | 0 |
| 3 | q3 | 0 | L3 | 0 |

**Kinematika maju.** Dengan $r$ jarak mendatar ujung lengan dari sumbu tegak:

$$
r = L_2\cos q_2 + L_3\cos(q_2+q_3)
$$

$$
x = r\cos q_1,\qquad y = r\sin q_1,\qquad z = L_1 + L_2\sin q_2 + L_3\sin(q_2+q_3)
$$

**Kinematika balik.** Untuk target $(x, y, z)$, ambil $\rho = \sqrt{x^2+y^2}$ dan $s = z - L_1$:

$$
q_1 = \mathrm{atan2}(y, x),\qquad
\cos q_3 = \frac{\rho^2 + s^2 - L_2^2 - L_3^2}{2 L_2 L_3},\qquad
q_3 = \mp\arccos(\cos q_3)
$$

$$
q_2 = \mathrm{atan2}(s, \rho) - \mathrm{atan2}\left(L_3\sin q_3, L_2 + L_3\cos q_3\right)
$$

- Tanda $q_3$ memilih **siku atas** ($q_3 \lt 0$) atau siku bawah. Sampai empat solusi dihitung (bahu depan/belakang × siku atas/bawah).
- Misi memakai siku atas, karena di bawah tinggi bahu solusi siku bawah hampir selalu melanggar batas q2 atau menembus lantai.
- `ik_aman()` menambahkan pemeriksaan fisik: link tidak menembus lantai dan tidak menabrak kolom pangkal.

**Singularitas.** Determinan Jacobian posisi:

$$
\det J = -L_2 L_3\thinspace r \sin q_3
$$

Lengan singular bila terentang atau terlipat lurus ($\sin q_3 = 0$) atau bila ujungnya tepat di sumbu tegak ($r = 0$).

FK dan IK diuji silang dengan TF dari `robot_state_publisher`; selisih terbesar 2,5 × 10⁻¹⁶ m.

## 4. Dinamika

$$
M(\mathbf q)\thinspace \ddot{\mathbf q} + \mathbf c(\mathbf q,\dot{\mathbf q}) + B\thinspace \dot{\mathbf q} + G(\mathbf q) = \boldsymbol\tau
$$

Torsi gravitasi lengan (dengan $G_1 = 0$ karena sendi 1 berputar pada sumbu tegak):

$$
G_2 = g\left[m_2\tfrac{L_2}{2}\cos q_2 + m_3\left(L_2\cos q_2 + \tfrac{L_3}{2}\cos(q_2+q_3)\right)\right],\qquad
G_3 = g\thinspace m_3\tfrac{L_3}{2}\cos(q_2+q_3)
$$

Model ini dipakai untuk G(q) di kontroler, penyetelan gain, dan pemeriksaan torsi sebelum lintasan dikirim. Model dibandingkan dengan Gazebo lewat uji torsi terbuka: galatnya di bawah 1 mrad untuk semua kasus.

![Respons Gazebo dan model](gambar/tahap3_model_vs_gazebo.png)

## 5. Pembangkit lintasan

Setiap segmen dari diam ke diam memakai polinomial kuintik. Dengan $\sigma = t/T$ dan $h = q_b - q_a$:

$$
q(t) = q_a + h\left(10\sigma^3 - 15\sigma^4 + 6\sigma^5\right)
$$

- Kecepatan puncaknya $1\text{,}875\thinspace h/T$, sehingga durasi segmen dipilih $T = 1\text{,}875\thinspace \max_j|\Delta q_j| / v_\text{maks}$, dibulatkan ke atas ke 1 ms. Batas referensi $v_\text{maks}$ = 1 rad/s (skala 1) dan 0,5 rad/s (skala 4).
- Bentuk umum kuintik (kecepatan dan percepatan ujung tidak nol) dipakai di via point yang dilewati tanpa berhenti.
- Urutan via point: HOME → di atas objek → ambil (diam 0,5 s) → di atas objek → di atas tujuan → letak (diam 0,5 s) → di atas tujuan → HOME.
- Profil kubik juga tersedia sebagai pembanding. Kubik memberi RMSE sedikit lebih kecil, tetapi percepatannya melompat di via point sehingga torsinya ikut melompat. Karena itu kuintik yang dipakai.
- **Seluruh titik lintasan diperiksa setiap 1 ms** sebelum dikirim, bukan hanya ujungnya. Interpolasi antara dua pose aman bisa menyapu lantai.

![Pick and place kuintik](gambar/tahap4_pnp_kuintik.png)

## 6. Kontroler sendi

Kontroler adalah plugin C++ `ros2_control` yang berjalan di setiap langkah fisika (1 kHz). Node Python sempat diukur sebagai alternatif: latensinya 2–3 ms, dan 0,2–1% langkah terlewat, sehingga hasilnya tidak bisa diulang persis.

$$
\tau_j = \mathrm{sat}\left(G_j(\mathbf q) + K_{p,j}\thinspace e_j + I_j + K_{d,j}\thinspace \dot e_j\right),\qquad
e_j = q_{r,j} - q_j,\quad \dot e_j = \dot q_{r,j} - \dot q_j
$$

$$
I_{j,k} = I_{j,k-1} + K_{i,j}\thinspace e_{j,k}\thinspace \Delta t
$$

- **Integral disimpan dalam satuan torsi**, jadi perubahan Ki oleh fuzzy tidak membuat torsi melompat.
- **Anti-windup**: integral berhenti bertambah saat torsi jenuh, kecuali bila arahnya mengurangi kejenuhan.
- **G(q) hanya memuat massa lengan**, bukan beban. Beban adalah gangguan yang harus diatasi kontroler, dan itulah yang diuji.
- Suku D memakai kecepatan referensi, jadi tidak ada lonjakan saat referensi berubah.

**Penyetelan PID nominal**: penempatan tiga kutub kembar di $s = -\omega$, dengan $M_{jj}$ inersia terbesar sepanjang misi:

$$
K_p = 3M_{jj}\omega^2,\qquad K_i = M_{jj}\omega^3,\qquad K_d = 3M_{jj}\omega - B,\qquad \omega = 30\ \text{rad/s}
$$

| Skala | Kp (sendi 1 / 2 / 3) | Ki | Kd |
|---|---|---|---|
| 1 | 41,29 / 45,31 / 4,080 | 412,9 / 453,1 / 40,80 | 1,326 / 1,460 / 0,08601 |
| 4 | 42 280 / 46 400 / 4 178 | 422 800 / 464 000 / 41 780 | 1 384 / 1 521 / 113,7 |

Satuan: N·m/rad, N·m/(rad·s), dan N·m·s/rad.

**Tiga kontroler yang dibandingkan**

| Nama | Gain |
|---|---|
| PID nominal | Kp0, Ki0, Kd0 dari penempatan kutub |
| PID tinggi | tetap 1,5 × Kp0; 1 × Ki0; 2 × Kd0 (sama dengan batas atas fuzzy untuk ketiga gain) |
| PID-fuzzy | gain berubah setiap langkah menurut e dan ė |

PID tinggi ditambahkan agar terlihat apakah keunggulan fuzzy datang dari penjadwalannya atau hanya dari gain yang lebih besar.

## 7. Penjadwal gain fuzzy

Mengikuti gagasan *fuzzy gain scheduling* Zhao, Tomizuka, dan Isaka (1993), dengan batas gain yang disesuaikan.

1. **Masukan** e dan ė dinormalisasi lalu dipotong ke [−1, 1]: $\tilde e = e/E_j$ dan $\tilde{\dot e} = \dot e/(30\thinspace E_j)$, dengan $E_j = c\thinspace E_{0,j}$.
   - $E_0$ = galat maksimum PID nominal di skenario penyetelan: (1,82; 2,73; 7,79) mrad pada skala 1 dan (0,302; 0,634; 1,93) mrad pada skala 4.
   - Hanya $c$ yang disetel, dan nilai terpilih di kedua skala adalah $c = 4$.
2. **Fuzzifikasi**: lima himpunan (NB, NS, ZE, PS, PB) yang sama untuk e dan ė.
3. **25 aturan**, inferensi Mamdani: DAN = min, implikasi = min, penggabungan = maks.
4. **Defuzzifikasi** titik berat $y_c$. Dengan himpunan S dan B di tepi, titik berat hanya bisa bernilai 1/6 sampai 5/6, jadi hasilnya dinormalisasi ulang: $k' = (y_c - 1/6) / (5/6 - 1/6)$. Dengan begitu $k_p', k_d', k_i' \in [0, 1]$.
5. **Gain**:

$$
K_p = K_{p0}(1 + 0\text{,}5\thinspace k_p'),\qquad K_d = K_{d0}(1 + k_d'),\qquad K_i = K_{i0}(0\text{,}5 + 0\text{,}5\thinspace k_i')
$$

### Fungsi keanggotaan

Semua himpunan berbentuk segitiga dengan puncak 1; yang di tepi hanya setengah segitiga. Diambil dari `MF_IN` dan `MF_OUT` di [`fuzzy.py`](../src/lengan_eksperimen/lengan_eksperimen/fuzzy.py), kode yang membuat tabel untuk kontroler C++.

| Masukan (e dan ė ternormalisasi) | Mulai | Puncak | Akhir |
|---|---|---|---|
| NB (negatif besar) | −1 | −1 | −0,5 |
| NS (negatif kecil) | −1 | −0,5 | 0 |
| ZE (nol) | −0,5 | 0 | 0,5 |
| PS (positif kecil) | 0 | 0,5 | 1 |
| PB (positif besar) | 0,5 | 1 | 1 |

| Keluaran (sebelum normalisasi ulang) | Mulai | Puncak | Akhir |
|---|---|---|---|
| S (kecil) | 0 | 0 | 0,5 |
| M (sedang) | 0 | 0,5 | 1 |
| B (besar) | 0,5 | 1 | 1 |

![Fungsi keanggotaan masukan dan keluaran](gambar/fuzzy_fungsi_keanggotaan.png)

Masukan di luar [−1, 1] dipotong ke tepi, jadi galat yang sangat besar diperlakukan sebagai NB atau PB penuh.

### Aturan

Baris = e, kolom = ė:

| $k_p'$ | NB | NS | ZE | PS | PB |
|---|---|---|---|---|---|
| NB | B | B | B | B | M |
| NS | B | B | M | M | S |
| ZE | S | S | S | S | S |
| PS | S | M | M | B | B |
| PB | M | B | B | B | B |

| $k_d'$ | NB | NS | ZE | PS | PB |
|---|---|---|---|---|---|
| NB | S | S | S | M | B |
| NS | S | S | M | B | B |
| ZE | B | M | S | M | B |
| PS | B | B | M | S | S |
| PB | B | M | S | S | S |

| $k_i'$ | NB | NS | ZE | PS | PB |
|---|---|---|---|---|---|
| NB | B | B | M | S | S |
| NS | B | B | B | M | S |
| ZE | S | M | B | M | S |
| PS | S | M | B | B | B |
| PB | S | S | M | B | B |

- **Gain sama dengan PID nominal hanya bila e dan ė sama-sama nol.** Di titik itu $k_p' = 0$, $k_d' = 0$, $k_i' = 1$, sehingga ketiga pengalinya tepat 1. Bila e nol tetapi ė tidak, gain sudah berubah. Pengali dari tabel yang dipakai kontroler:

  | e ternormalisasi | ė ternormalisasi | Kp | Ki | Kd |
  |---|---|---|---|---|
  | 0 | 0 | 1 | 1 | 1 |
  | 0 | ±0,5 | 1 | 0,75 | 1,5 |
  | 0 | ±1 | 1 | 0,5 | 2 |
  | ±0,5 | 0 | 1,25 | 1 | 1,5 |
  | ±1 | 0 | 1,5 | 0,75 | 1 |

- Batas gain dipilih supaya semua sudutnya stabil menurut analisis linear. Rentang asli Zhao untuk Ki memberi nilai sampai 5,3 kali nominal dan hampir tidak teredam pada inersia besar, jadi tidak dipakai.
- Evaluasi `scikit-fuzzy` langsung butuh sekitar 0,42 ms per sendi, terlalu lambat untuk loop 1 ms. Karena itu permukaan gain dihitung sekali menjadi tabel 201 × 201, lalu diinterpolasi bilinear di C++. Selisih terbesar terhadap `scikit-fuzzy` 0,0079 (dari rentang 0–1) pada 20 000 titik acak.

![Permukaan gain fuzzy](gambar/tahap5_permukaan_gain.png)

**Cara memilih c.** Skenario dan beban penyetelan dipisah dari evaluasi. Dari tujuh nilai c, dua gugur karena perubahan gainnya terlalu kasar. Lima sisanya hampir sama baiknya (berbeda di bawah 1%), sehingga aturan seri yang ditetapkan di awal memilih c terbesar, yaitu yang paling dekat dengan PID nominal.

## 8. Integrasi ros2_control, Gazebo, dan MoveIt 2

**ros2_control dan Gazebo**

- `gz_ros2_control` menyediakan antarmuka perintah **torsi** (`effort`) dan antarmuka keadaan posisi, kecepatan, dan torsi.
- Fisika Gazebo (DART) berjalan dengan langkah 1 ms, dan kontroler dihitung di setiap langkah.
- Simulasi dimulai dalam keadaan jeda, kontroler diaktifkan, baru jeda dilepas. Dengan begitu lengan langsung ditahan di HOME.
- Kontroler sinkron dengan fisika, sehingga run tanpa derau yang diulang memberi hasil **identik bit demi bit**.
- Referensi masuk lewat `/kontroler_sendi/trajektori` (`JointTrajectory`), dan log 1 kHz keluar di `/kontroler_sendi/log`.

**MoveIt 2**

```mermaid
sequenceDiagram
  participant A as Misi
  participant M as MoveIt 2
  participant J as jembatan_ftj
  participant K as Kontroler C++
  A->>M: /compute_ik (posisi saja, tebakan awal ik_aman)
  M-->>A: sudut sendi
  A->>A: cek terhadap IK analitik
  A->>M: rencana ke joint goal (Pilz PTP + TOTG)
  M->>J: FollowJointTrajectory
  J->>J: validasi tiap 1 ms, tolak bila tidak aman
  J->>K: JointTrajectory
  K-->>J: keadaan sendi
  J-->>M: berhasil / gagal
```

- Kontroler bawaan MoveIt untuk torsi memakai PID-nya sendiri. Jembatan `jembatan_ftj` dibuat supaya lintasan MoveIt tetap dijalankan PID atau PID-fuzzy proyek ini.
- IK numerik (KDL) menemukan solusi 500 dari 500 target utama bila diberi tebakan awal yang baik. Dengan tebakan acak hanya 368 yang benar dan pada cabang yang diinginkan.
- Perbandingan kontroler memakai lintasan kuintik sendiri sebagai acuan (jalur A). Lintasan MoveIt dipakai sebagai pemeriksaan kedua (jalur B).

## 9. Gripper dan konveyor

- **Gripper** adalah sendi tetap antara lengan dan objek yang dibuat plugin pada waktu terjadwal, bukan jepitan dengan gaya. Sendi hanya terbentuk bila empat syarat terpenuhi pada langkah itu (nilai skala 4): jarak ≤ 4 mm, kecepatan sendi ≤ 0,01 rad/s, geser objek ≤ 4 mm, dan miring ≤ 1°.
- **Konveyor**: dua sabuk masuk dan dua sabuk keluar. Sabuknya benda diam; plugin yang menggerakkan kubus di atasnya dengan perintah kecepatan.
- **Jadwal produksi kontinu**: lengan langsung menuju kubus berikutnya tanpa kembali ke HOME, dan delapan kubus dipakai berulang.
- **Meja putar** di stasiun ambil memutar kubus ±35°, karena lengan tanpa pergelangan tidak bisa menyesuaikan arah jari. Ini penyederhanaan, dijelaskan di [KETERBATASAN.md](KETERBATASAN.md).

![Sel kerja](gambar/sel_pabrik.png)

### Kriteria satu misi (skala 4)

| # | Kriteria | Ambang |
|---|---|---|
| K1 | lintasan aman, dicek sebelum run | batas sendi, kecepatan, torsi; badan link ke objek ≥ 8 mm, gripper ke objek ≥ 4 mm |
| K2 | objek berhasil dilekatkan | keempat syarat di atas |
| K3 | objek tidak jatuh | pose relatif berubah ≤ 4 mm |
| K4 | tidak ada tabrakan | objek tidak tergeser > 4 mm sebelum lekat dan setelah lepas |
| K5 | objek di tujuan | mendatar ≤ 12 mm, tinggi ± 4 mm, diam |
| K6 | lengan kembali ke HOME | galat ujung ≤ 4 mm dan diam |
| K7 | misi selesai | tanpa batas waktu terlampaui |

## 10. Panel kontrol

Panel berada di sisi kanan jendela Gazebo. Lengan dan konveyor dikendalikan terpisah, masing-masing dengan START, STOP, dan E-STOP, ditambah satu RESET bersama.

![Panel kontrol di Gazebo](gambar/gui_panel.png)

### Keadaan lengan

| Keadaan | Arti | Lampu menara |
|---|---|---|
| SIAP_HOME | diam di HOME, menunggu Start | kuning |
| JALAN | menjalankan misi | hijau |
| TUNGGU | menunggu kubus siap atau stasiun letak kosong | kuning |
| BERHENTI_BERTAHAP | menuju berhenti di HOME | kuning |
| TAHAN | E-Stop sudah di-reset, lengan masih membeku | kuning |
| ESTOP | referensi dibekukan, terkunci | merah |

| Dari \ perintah | Start | Stop | E-Stop | Reset |
|---|---|---|---|---|
| SIAP_HOME | JALAN | – | ESTOP | – |
| JALAN | – | BERHENTI_BERTAHAP | ESTOP | – |
| TUNGGU | – | BERHENTI_BERTAHAP | ESTOP | – |
| BERHENTI_BERTAHAP | JALAN | – | ESTOP | – |
| TAHAN | JALAN (lanjut dari titik beku) | BERHENTI_BERTAHAP | ESTOP | – |
| ESTOP | – | – | – | TAHAN |

**Stop bergantung pada isi gripper:**

- belum menjepit: misi dibatalkan, lengan mundur di jalur yang sama lalu pulang; misi itu diulang pada Start berikutnya;
- sudah menjepit: objek diletakkan dulu, baru pulang.

### Keadaan konveyor

| Keadaan | Arti |
|---|---|
| BERHENTI | tidak ada kubus bergerak |
| JALAN | kubus dilepas dan diangkut |
| KURAS | tidak ada kubus baru; yang di jalan diselesaikan |
| TAHAN | E-Stop sudah di-reset, masih membeku |
| ESTOP | semua kubus membeku seketika, terkunci |

| Dari \ perintah | Start | Stop | E-Stop | Reset |
|---|---|---|---|---|
| BERHENTI | JALAN | – | ESTOP | – |
| JALAN | – | KURAS | ESTOP | – |
| KURAS | JALAN | – | ESTOP | – |
| TAHAN | JALAN (lanjut) | KURAS | ESTOP | – |
| ESTOP | – | – | – | TAHAN |

### Interlock

1. Lengan tidak turun meletakkan bila stasiun letak masih terisi atau sabuk keluarnya sedang ESTOP.
2. Lengan tidak turun mengambil sebelum kubus diam di stasiun ambil.
3. Urutan misi tidak pernah dilompati; misi yang gagal lekat diulang.
4. Tidak pernah ada dua kubus di satu stasiun.

![Lampu status: jalan, tahan, E-Stop](gambar/panel_lampu_status.png)

*Dari atas: JALAN (hijau), TAHAN (kuning), ESTOP (merah).*
