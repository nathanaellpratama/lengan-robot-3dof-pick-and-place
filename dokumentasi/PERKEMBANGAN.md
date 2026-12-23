# Perkembangan proyek

Rekap per tahap: apa yang dibuat, hasil uji utamanya, serta masalah yang ditemukan dan perbaikannya. Tanggal diambil dari riwayat git.

| Tanggal | Tahap |
|---|---|
| 8 Des 2026 | [1–4](#tahap-1-model-lengan-8-desember): model, kinematika, Gazebo, kontroler PID; awal tahap 5 |
| 12 Des 2026 | [5](#tahap-5-pid-fuzzy-8-dan-12-desember): evaluasi PID-fuzzy; [6](#tahap-6-moveit-2-12-desember): MoveIt 2 |
| 13 Des 2026 | [7](#tahap-7-lengan-skala-4-dan-pick-and-place-13-desember): lengan skala 4 dan pick and place |
| 17 Des 2026 | [8](#tahap-8-variasi-beban-17-desember): eksperimen variasi beban |
| 18–19 Des 2026 | [Tampilan sel](#tampilan-sel-kerja-1819-desember) dan [produksi kontinu](#produksi-kontinu-19-desember) |
| 20 Des 2026 | [Panel kontrol](#panel-kontrol-20-desember) |
| 22–23 Des 2026 | [Tampilan pabrik](#tampilan-pabrik-2223-desember) dan perbaikan kedip |

## Tahap 1: model lengan (8 Desember)

**Dibuat:** model URDF/Xacro lengan tiga sendi putar, tampil di RViz2 dan bisa digerakkan dengan slider.

**Hasil:** posisi ujung pada lima pose cocok dengan hitungan tangan, galat di bawah 10⁻¹⁵ m.

## Tahap 2: kinematika (8 Desember)

**Dibuat:** kinematika maju dan balik analitik, parameter DH, Jacobian, dan pemeriksa tabrakan dengan lantai dan kolom.

**Hasil:** 44 uji lulus; selisih terhadap TF paling besar 2,5 × 10⁻¹⁶ m.

| Masalah | Perbaikan |
|---|---|
| Solusi siku bawah bisa menembus lantai 10,4 mm walaupun semua batas sendi terpenuhi | `ik_aman()` memeriksa badan link, dan gerakan nyata memakai siku atas |
| Uji silang meleset 0,66 m karena node lain di komputer yang sama ikut mengirim data sendi | uji memakai `ROS_DOMAIN_ID` sendiri |

## Tahap 3: Gazebo dan kendali torsi (8 Desember)

**Dibuat:** simulasi Gazebo dengan `ros2_control` berantarmuka torsi, dan model dinamika lengan.

**Hasil:** respons Gazebo cocok dengan model (galat di bawah 1 mrad), stabil 10 detik tanpa torsi.

| Masalah | Perbaikan |
|---|---|
| `ros2_control` tidak membatasi perintah torsi | kontroler menjenuhkan torsinya sendiri dan memakai anti-windup |
| Dua simulasi bisa saling mengganggu walaupun domain ROS-nya berbeda | setiap uji juga memakai `GZ_PARTITION` unik |

## Tahap 4: PID dan lintasan (8 Desember)

**Dibuat:** kontroler PID + kompensasi gravitasi sebagai plugin C++ 1 kHz, lintasan kubik dan kuintik, serta alat untuk menjalankan skenario berulang.

**Hasil:** 18 run lulus dan run ulangan identik. RMSE ujung pada pick and place 0,20 mm.

| Masalah | Perbaikan |
|---|---|
| Kontroler Python terlambat 2–3 ms dan melewatkan 0,2–1% langkah | ditulis ulang sebagai plugin C++ |
| Lengan jatuh sebelum kontroler aktif | simulasi dimulai dalam keadaan jeda sampai kontroler aktif |
| Hasil antar-run berbeda sedikit karena urutan aktivasi | aktivasi dipaksa sebelum langkah fisika pertama |
| Profil kubik membuat torsi melompat sekitar 7 kali lebih besar daripada kuintik | kuintik dipakai |

## Tahap 5: PID-fuzzy (8 dan 12 Desember)

**Dibuat:** penjadwal gain fuzzy (25 aturan) sebagai tabel yang dibaca kontroler C++, model sensor berderau, dan evaluasi tiga kontroler.

**Hasil:** 123 run evaluasi. PID bergain tinggi melacak paling teliti, PID-fuzzy di tengah dengan overshoot terkecil, dan PID nominal paling tahan derau. Rinciannya di [HASIL_EKSPERIMEN.md](HASIL_EKSPERIMEN.md).

| Masalah | Perbaikan |
|---|---|
| Menghitung fuzzy langsung butuh 0,42 ms per sendi | tabel 201 × 201 dengan interpolasi |
| Perubahan Ki bisa membuat torsi melompat | integral disimpan dalam satuan torsi |
| Keunggulan fuzzy bisa saja hanya karena gain lebih besar | ditambah pembanding ketiga, PID bergain tinggi |
| Skenario yang sama untuk menyetel dan menilai akan memihak fuzzy | skenario penyetelan dan evaluasi dipisah |

## Tahap 6: MoveIt 2 (12 Desember)

**Dibuat:** konfigurasi MoveIt 2 dan jembatan yang meneruskan lintasannya ke kontroler sendiri.

**Hasil:** IK MoveIt cocok dengan IK analitik pada 500 dari 500 target bila tebakan awalnya baik. Misi tujuh titik berhasil. Pilz PTP + TOTG dipilih sebagai perencana.

| Masalah | Perbaikan |
|---|---|
| Kontroler bawaan MoveIt akan melewati PID-fuzzy | dibuat action server sendiri |
| Validasi lintasan 5 detik butuh 7,3 detik sehingga MoveIt kehabisan waktu | validasi dibagi ke 8 proses, sekitar 0,55 detik |
| RViz tidak pernah terbuka karena argumen launch tertimpa | urutan launch diperbaiki |
| Ruckig ternyata tidak menghaluskan lintasan | tidak dipakai |

## Tahap 7: lengan skala 4 dan pick and place (13 Desember)

**Dibuat:** semua ukuran diparameterkan dari satu berkas, gripper, plugin lekat/lepas, misi pick and place, dan sel konveyor.

**Hasil:**

- 180 dari 180 run lulus (20 pasangan titik acak × 3 kontroler × 3 beban).
- Konveyor bergantian 60 dari 60 siklus (3 kontroler × 2 massa × 10 siklus).
- Pada skala 1, hasil lama terulang bit demi bit setelah kode diparameterkan.

| Masalah | Perbaikan |
|---|---|
| Lengan tanpa pergelangan tidak bisa mengatur kemiringan objek | gripper dipasang miring tetap, dan pasangan titik dibatasi |
| Dua run konveyor pertama tidak sah: kecepatan kubus dibaca di kerangka yang salah, dan gesekan menggeser kubus 21,6 mm | gerak kubus di plugin diperbaiki, semua diulang |
| Batas percepatan MoveIt tidak bisa dipenuhi pada skala 4 | batas skala 1 diskalakan |

## Tahap 8: variasi beban (17 Desember)

**Dibuat:** eksperimen beban sampai 25,6 kg, sensor berderau, lintasan MoveIt, dan beban yang hilang mendadak.

**Hasil:** 177 run baru, dan 9 dari 9 ulangan identik. PID nominal berosilasi pada beban terberat (15/20), sedangkan dua lainnya 20/20. Dengan derau, hanya PID nominal yang getarannya di bawah ambang.

| Masalah | Perbaikan |
|---|---|
| Sambungan rekaman MoveIt 1 ms menambah lonjakan percepatan buatan | dipersempit menjadi 1 µs, dicatat sebagai perubahan setelah run uji |
| Tingkat keberhasilan tidak menangkap osilasi | getaran dan galat selalu dilaporkan bersamanya |

## Tampilan sel kerja (18–19 Desember)

**Dibuat:** lengan bergaya industri, gripper, konveyor, portal, pagar, dan lampu menara. Semuanya hanya gambar.

**Hasil:** setiap perubahan tampilan diuji ulang; fisika dan 60 siklus konveyor tetap identik.

![Sel kerja dari dekat](gambar/sel_dekat_lengan.png)

## Produksi kontinu (19 Desember)

**Dibuat:** lengan langsung menuju kubus berikutnya tanpa kembali ke HOME, dengan delapan kubus yang dipakai berulang.

**Hasil:** waktu siklus turun dari 29,98 menjadi 24,87 detik. Uji ketahanan 100 transfer (PID-fuzzy) dan 30 transfer (masing-masing PID) selesai.

| Masalah | Perbaikan |
|---|---|
| Semua transfer gagal syarat "kubus tidak tergeser", karena jendela ukurnya mencakup gerak sabuk | jendela diubah ke saat lengan mulai turun; kedua angka dilaporkan |
| Mode kecepatan demo gagal pada transfer pertama (3/4) | tidak diperbaiki; dicatat sebagai keterbatasan |
| Kubus terlihat muncul dan hilang | perpindahannya disembunyikan di dalam portal |

![Portal dari dekat](gambar/sel_dekat_portal.png)

## Panel kontrol (20 Desember)

**Dibuat:** panel di jendela Gazebo dengan Start, Stop, E-Stop, dan Reset untuk lengan dan konveyor, serta mesin keadaan di baliknya.

**Hasil:** Stop 27/27, jeda lanjut 15/15, perintah acak 30/30. **E-Stop 12/15, tidak lulus penuh.**

| Masalah | Perbaikan |
|---|---|
| Setelah E-Stop, lengan baru bergerak sampai 15 detik kemudian karena menunggu pemeriksaan jalur | jalur lanjut memakai potongan jalur yang sudah diperiksa, dan pemeriksaan penuh berjalan di latar. Jeda menjadi 0,13–0,47 detik |
| Stop saat gripper kosong tetap menyelesaikan seluruh misi | misi dibatalkan dan lengan pulang |
| Sisa ayunan setelah E-Stop saat membawa 12,8 kg | varian rem lain dicoba, hasilnya lebih buruk (9/15), dan ditolak |

![Panel kontrol](gambar/gui_panel.png)

## Tampilan pabrik (22–23 Desember)

**Dibuat:** sel ditempatkan di dalam bangunan pabrik, dan jendela Gazebo diringkas.

**Hasil:** sepuluh kriteria tampilan lulus, dan fisika tetap identik. Tampilan akhir berisi 88 490 segitiga.

| Masalah | Perbaikan |
|---|---|
| Memori GUI naik 481 MB pada run pertama | gedung digabung menjadi 10 benda dan bayangan detail dimatikan |
| Tampilan berkedip satu frame setelah sekitar 3 menit | semua lampu titik dan sorot diganti lampu terarah; tidak ada kedip pada 18 425 frame |
| Garis putih besar muncul saat lantai diklik | ternyata kotak seleksi; pemilihan objek dimatikan |
| Memori GUI terus tumbuh selama jendela terbuka | berasal dari driver grafis WSL dan **belum teratasi** |
