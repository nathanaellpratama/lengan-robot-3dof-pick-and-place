# Hasil eksperimen: PID vs PID-fuzzy

Tiga kontroler dibandingkan dengan struktur, lintasan, laju loop, dan beban yang sama. Yang berbeda hanya cara menentukan gain (rinciannya di [RANCANGAN.md](RANCANGAN.md#6-kontroler-sendi)):

| Kontroler | Kp | Ki | Kd |
|---|---|---|---|
| **PID nominal** | 1 × Kp0 | 1 × Ki0 | 1 × Kd0 |
| **PID tinggi** | **1,5 × Kp0** | **1 × Ki0** (tidak dinaikkan) | **2 × Kd0** |
| **PID-fuzzy** | berubah, 1–1,5 × Kp0 | berubah, 0,5–1 × Ki0 | berubah, 1–2 × Kd0 |

Kp0, Ki0, dan Kd0 adalah gain PID nominal dari penempatan kutub, berbeda untuk tiap sendi dan skala. Pengalinya sama untuk ketiga sendi dan kedua skala. Gain PID tinggi tetap sepanjang gerakan, dan setiap pengalinya sama dengan batas atas PID-fuzzy.

## Kesimpulan

**Tidak ada kontroler yang unggul di semua ukuran.**

| Keadaan | Terbaik | PID-fuzzy |
|---|---|---|
| Pelacakan tanpa derau, semua beban | PID tinggi | di tengah, lebih baik dari nominal |
| Beban terberat (25,6 kg) | PID tinggi | misi 20/20; PID nominal 15/20 |
| Sensor berderau: misi pick and place **skala 4**, objek 6,4 kg, 5 benih ([bagian 4](#4-sensor-berderau-skala-4)) | PID nominal | getaran di atas ambang pada 5 dari 5 benih |
| Beban hilang mendadak, pulih ke 0,4 mm | PID nominal (6,4 dan 12,8 kg) | paling lambat pada 12,8 kg |
| Overshoot pada lompatan referensi | PID-fuzzy | 45% → 17% (skala 1, tanpa beban) |

Baris sensor berderau hanya berlaku untuk skenario itu. Dengan beban terpasang tetap di ujung lengan, PID-fuzzy berhasil 5/5 pada skala 1 ([bagian 1](#1-lengan-kecil-skala-1-beban-tetap-di-ujung)) dan 3/5 pada skala 4 ([bagian 2](#2-lengan-besar-skala-4-beban-tetap-di-ujung)). PID nominal tetap yang getarannya terkecil di ketiganya.

Keunggulan PID-fuzzy atas PID nominal **kemungkinan** berasal dari gain yang lebih besar saat galat besar, bukan dari penjadwalannya: PID tinggi yang memakai kelipatan gain itu secara tetap sudah memberi galat lebih kecil. Ini dugaan. Untuk mengujinya perlu pembanding lain, misalnya gain tetap setara rata-rata gain fuzzy.

## Cara menguji

- Semua hasil dari simulasi Gazebo dengan langkah 1 ms, setiap run memakai Gazebo baru.
- Tanpa derau, run yang diulang **identik bit demi bit**, jadi pengulangan tidak menambah informasi. Variasi datang dari pasangan titik ambil–letak yang diacak atau dari benih derau.
- Metrik, ambang, dan skenario ditetapkan sebelum evaluasi. Skenario penyetelan fuzzy terpisah dari skenario evaluasi. Pengecualiannya dicatat di [KETERBATASAN.md](KETERBATASAN.md#2-definisi-yang-diubah-setelah-melihat-hasil).
- **Galat ujung** = jarak ujung lengan ke posisi yang diperintahkan. **RMSE** = akar rata-rata kuadratnya sepanjang misi. K1–K7 = kriteria lulus misi ([tabel](RANCANGAN.md#kriteria-satu-misi-skala-4)).

| Kelompok | Skala | Isi | Jumlah run |
|---|---|---|---|
| A | 1 | menahan, lompatan referensi, pick and place, dan pick and place berderau; beban tetap di ujung | 123 |
| B | 4 | sama dengan A, semua besaran diskalakan | 123 |
| C | 4 | misi pick and place, 20 pasangan acak, 0–12,8 kg | 180 |
| D | 4 | tambahan beban sampai 25,6 kg, derau, lintasan MoveIt, beban hilang mendadak | 177 baru |

## 1. Lengan kecil (skala 1), beban tetap di ujung

| Skenario | Ukuran | PID nominal | PID tinggi | PID-fuzzy |
|---|---|---|---|---|
| pick and place, 0 / 0,1 / 0,2 kg | RMSE ujung (mm) | 0,203 / 0,299 / 0,443 | **0,167 / 0,233 / 0,336** | 0,196 / 0,282 / 0,406 |
| pick and place, 0 / 0,1 / 0,2 kg | galat maksimum (mm) | 0,523 / 0,881 / 1,392 | **0,467 / 0,580 / 0,921** | 0,511 / 0,792 / 1,216 |
| menahan HOME, 0,2 kg | simpangan saat mulai (mm) | 12,8 | **8,3** | 10,0 |
| lompatan referensi, 0 / 0,2 kg | overshoot terbesar (%) | 45,2 / 51,4 | 30,5 / 35,7 | **16,7 / 20,0** |
| lompatan referensi, 0 / 0,2 kg | waktu settling 2% (s) | **0,388** / 0,845 | 0,516 / **0,524** | 0,548 / 0,532 |
| sensor berderau, 0,1 kg, 5 benih | getaran sendi 3 (rad/s, ambang 0,02) | **0,0126** | 0,0244 | 0,0156 |
| semua skenario | run berhasil | 41/41 | 36/41 | 41/41 |

Lima kegagalan PID tinggi semuanya pada skenario berderau, karena getarannya melebihi ambang.

![Metrik utama skala 1](gambar/tahap5_evaluasi_utama.png)

![Pick and place berderau, skala 1](gambar/tahap5_evaluasi_derau.png)

![Contoh deret waktu, 0,2 kg](gambar/tahap5_evaluasi_waktu.png)

Respons PID nominal terhadap lompatan referensi, tanpa beban (tahap 4):

![Lompatan referensi, PID nominal](gambar/tahap4_step.png)

## 2. Lengan besar (skala 4), beban tetap di ujung

| Skenario | Ukuran | PID nominal | PID tinggi | PID-fuzzy |
|---|---|---|---|---|
| pick and place, 0 / 6,4 / 12,8 kg | RMSE ujung (mm) | 0,122 / 0,181 / 0,261 | **0,111 / 0,159 / 0,224** | 0,121 / 0,178 / 0,252 |
| pick and place, 0 / 6,4 / 12,8 kg | galat maksimum (mm) | 0,302 / 0,635 / 1,015 | **0,265 / 0,467 / 0,717** | 0,290 / 0,581 / 0,916 |
| lompatan referensi, 0 / 12,8 kg | overshoot sendi 3 (%) | 32,5 / 40,1 | 16,6 / 21,7 | **14,0 / 18,8** |
| lompatan referensi, 0 / 12,8 kg | waktu settling 2% (s) | **0,532** / 1,004 | 0,592 / **0,576** | 0,731 / 0,687 |
| sensor berderau, 6,4 kg, 5 benih | getaran sendi 3 (rad/s, ambang 0,02) | **0,0133** | 0,0256 | 0,0189 |
| sensor berderau, 6,4 kg, 5 benih | berhasil | 5/5 | 0/5 | 3/5 |

Urutan kontrolernya sama dengan skala 1. Galat tidak membesar empat kali, dugaan karena kecepatan kontroler (ω = 30 rad/s) tidak ikut diperlambat menurut skala.

![Pick and place berderau, skala 4](gambar/skala4_evaluasi_derau.png)

## 3. Misi pick and place dengan variasi beban (skala 4)

Dua puluh pasangan titik ambil–letak acak yang sama untuk ketiga kontroler. Nilai = median dari 20 pasangan.

| Ukuran | Massa | PID nominal | PID tinggi | PID-fuzzy |
|---|---|---|---|---|
| galat puncak saat mengangkat (mm) | 0 kg | 0,31 | **0,23** | 0,29 |
| | 6,4 kg | 3,78 | **2,43** | 3,07 |
| | 12,8 kg | 7,39 | **4,86** | 6,01 |
| | 19,2 kg | 10,97 | **7,37** | 8,78 |
| | 25,6 kg | 16,71 | **9,92** | 11,64 |
| RMSE sepanjang misi (mm) | 0 kg | 0,12 | 0,11 | 0,12 |
| | 6,4 kg | 0,36 | **0,30** | 0,33 |
| | 12,8 kg | 0,72 | **0,51** | 0,59 |
| | 19,2 kg | 1,57 | **0,74** | 0,86 |
| | 25,6 kg | 16,84 | **1,01** | 1,19 |
| torsi puncak sendi 2 (N·m, batas 780) | 25,6 kg | 780 (jenuh) | 543 | 560 |
| jarak objek ke tujuan (mm) | 12,8 kg | 2,11 | 2,04 | 2,14 |

![Galat terhadap beban](gambar/tahap8_G1_galat_vs_beban.png)

- Dengan objek 6,4–25,6 kg, galat PID tinggi terkecil dan PID nominal terbesar di **semua** 20 pasangan.
- Posisi akhir objek hampir sama untuk ketiganya sampai 12,8 kg, karena selisihnya didominasi geometri lengan tanpa pergelangan.
- Pada 25,6 kg PID nominal berosilasi sampai torsinya jenuh.

![Torsi](gambar/tahap8_G5_torsi.png)

### Tingkat keberhasilan (K1–K7, selang Wilson 95%)

| Massa | PID nominal | PID tinggi | PID-fuzzy |
|---|---|---|---|
| 0; 6,4; 12,8; 19,2 kg (masing-masing) | 20/20 [83,9–100%] | 20/20 [83,9–100%] | 20/20 [83,9–100%] |
| 25,6 kg | **15/20 [53,1–88,8%]** | 20/20 [83,9–100%] | 20/20 [83,9–100%] |

![Tingkat keberhasilan](gambar/tahap8_G7_tingkat_keberhasilan.png)

Cara membacanya:

- Sampai 19,2 kg semua lulus, jadi angka ini **tidak membedakan kontroler**.
- Pada 25,6 kg, uji McNemar eksak memberi p = 0,0625: belum cukup kuat pada taraf 5%.
- Kelima kegagalan itu meleset 12,7–13,7 mm, hanya sedikit di atas batas 12 mm. Dengan batas 14 mm hasilnya akan 20/20.
- K1–K7 tidak memeriksa osilasi saat objek dibawa. Pada 25,6 kg PID nominal lulus 15 kali walaupun ujungnya sempat menyimpang puluhan milimeter. Karena itu tingkat keberhasilan harus dibaca bersama galat.

## 4. Sensor berderau (skala 4)

Model derau: encoder 14 bit ditambah derau Gauss 0,1 mrad, kecepatan dari beda mundur yang ditapis 5 ms. Objek 6,4 kg, lima benih.

| Ukuran | PID nominal | PID tinggi | PID-fuzzy |
|---|---|---|---|
| getaran saat diam di HOME (rad/s, ambang 0,02) | **0,016–0,018** | 0,032–0,039 | 0,022–0,028 |
| getaran di bawah ambang | **5/5** | 0/5 | 0/5 |
| objek berhasil dilekatkan (kecepatan ≤ 0,01 rad/s) | **3/5** | 1/5 | 1/5 |
| misi lulus K1–K7 | **3/5** | 0/5 | 0/5 |
| variasi torsi sendi 3 (N·m/s) | **3618** | 7005 | 4660 |

![Getaran](gambar/tahap8_G6_getaran.png)

- Urutannya berbalik dari kasus tanpa derau: gain besar ikut memperbesar derau.
- PID-fuzzy lebih halus daripada PID tinggi, tetapi lebih bergetar daripada PID nominal.
- PID-fuzzy lulus 3/5 pada bagian 2 dan 0/5 di sini. Ambang dan model deraunya sama; yang berbeda adalah muatan lengan saat getaran diukur (6,4 kg terpasang tetap di sana, hanya gripper di sini).
- Syarat lekat 0,01 rad/s sangat ketat untuk sensor berderau, jadi angka lulus lebih mencerminkan syarat itu daripada mutu pelacakan.

## 5. Pemulihan saat beban hilang mendadak (skala 4)

Lengan menahan HOME dengan objek, lalu objek dilepas di udara. Satu run per titik.

| Ukuran | Massa | PID nominal | PID tinggi | PID-fuzzy |
|---|---|---|---|---|
| puncak galat (mm) | 6,4 kg | 6,35 | **3,86** | 4,94 |
| | 12,8 kg | 12,72 | **7,73** | 9,70 |
| | 19,2 kg | 31,93 \* | 11,60 | 14,65 |
| | 25,6 kg | 23,50 \* | 15,48 | 19,80 \* |
| waktu pulih ke ≤ 0,4 mm (s) | 6,4 kg | **0,202** | 0,346 | 0,349 |
| | 12,8 kg | **0,215** | 0,409 | 0,455 |
| | 19,2 kg | 0,387 \* | 0,446 | 0,534 |
| | 25,6 kg | 0,268 \* | 0,473 | 0,593 \* |

\* Lengan **belum diam** saat objek dilepas. Nilainya bergantung pada fase osilasi, jadi tidak boleh dibandingkan.

![Respons setelah beban hilang](gambar/tahap8_G2_respons_lepas.png)

![Puncak dan waktu pemulihan](gambar/tahap8_G3_puncak_dan_pemulihan.png)

- PID nominal menyimpang paling jauh tetapi paling cepat pulih pada 6,4 dan 12,8 kg.
- Pada 19,2 kg PID nominal tidak bisa diam: osilasinya tumbuh dari 20 menjadi 25 mm selama 10 detik.
- Pada 25,6 kg PID-fuzzy menyisakan osilasi sekitar 0,6 mm yang tidak hilang dalam 10 detik. PID tinggi diam.

## 6. Lintasan sendiri dibanding lintasan MoveIt

Jalur A = kuintik sendiri. Jalur B = lintasan MoveIt (Pilz PTP + TOTG) yang direkam sekali lalu diputar ulang. RMSE misi dalam mm, satu run per sel:

| Massa | PID nominal A / B | PID tinggi A / B | PID-fuzzy A / B |
|---|---|---|---|
| 12,8 kg | 0,76 / 1,17 | 0,53 / 0,80 | 0,62 / 0,96 |
| 19,2 kg | 1,65 / 2,24 | 0,78 / 1,15 | 0,91 / 1,37 |
| 25,6 kg | 17,05 / 14,00 | 1,07 / 1,58 | 1,26 / 1,92 |

![Jalur A dan B](gambar/tahap8_G4_jalur_A_dan_B.png)

Urutan kontroler sama di kedua jalur. Jalur B lebih cepat **dan** berhenti di setiap titik, jadi selisih A–B tidak bisa dikaitkan ke satu sebab.

## 7. Konveyor dan produksi kontinu (skala 4)

| Uji | Massa | PID nominal | PID tinggi | PID-fuzzy |
|---|---|---|---|---|
| konveyor bergantian, siklus berhasil | 6,4 kg | 10/10 | 10/10 | 10/10 |
| | 12,8 kg | 10/10 | 10/10 | 10/10 |
| produksi kontinu, transfer berhasil | 12,8 kg | 30/30 | 30/30 | 100/100 |
| galat ujung maksimum, produksi (mm) | 12,8 kg | 7,42 | 4,87 | 6,00 |
| RMSE ujung, produksi (mm) | 12,8 kg | 0,64 | 0,44 | 0,53 |

- Total konveyor bergantian **60/60 siklus** = 3 kontroler × 2 massa × 10 siklus, dari enam run.

- Waktu siklus median 24,87 s, dibanding 29,98 s pada mode bergantian yang selalu kembali ke HOME. Waktunya sama untuk semua kontroler karena jadwalnya tetap.
- **100/100 bukan ukuran keandalan.** Run-nya deterministik dan siklusnya berulang, jadi angka ini hanya menunjukkan sistem tidak menurun selama operasi panjang.
- Angka itu memakai definisi "tidak ada tabrakan" yang diperbaiki setelah run pertama; lihat [KETERBATASAN.md](KETERBATASAN.md#2-definisi-yang-diubah-setelah-melihat-hasil).

![Waktu siklus](gambar/produksi_waktu_siklus.png)

## 8. Panel kontrol (skala 4, 12,8 kg)

| Uji | Hasil |
|---|---|
| E-Stop lengan: diam dalam 0,5 s, geser ≤ 5 mm | **12/15** (PID nominal 3/5, PID tinggi 5/5, PID-fuzzy 4/5) |
| Stop lengan, kosong dan membawa | 27/27 |
| Jeda lanjut setelah E-Stop ≤ 0,5 s | 15/15 (0,13–0,47 s; sebelum diperbaiki sampai 15,1 s) |
| Perintah acak, 30 benih | 30/30 |
| Produksi otomatis lewat panel | 30/30, waktu siklus sama |

Tiga kegagalan E-Stop semuanya terjadi saat membawa 12,8 kg:

| Kontroler | Fase | Kecepatan sendi setelah 0,5 s (ambang 0,02 rad/s) | Geser ujung 10 s (ambang 5 mm) |
|---|---|---|---|
| PID nominal | mengangkat | 0,168 | 5,83 |
| PID nominal | menurunkan | 0,160 | 4,93 |
| PID-fuzzy | menurunkan | 0,0209 | 0,68 |

![Jeda lanjut](gambar/panel_kh11_jeda.png)

![Stop saat gripper kosong](gambar/panel_kh10_stop.png)
