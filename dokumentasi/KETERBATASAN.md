# Keterbatasan

Ditulis apa adanya supaya hasilnya tidak dibaca lebih dari yang dibuktikan.

- [1. Kriteria yang tidak lulus](#1-kriteria-yang-tidak-lulus)
- [2. Definisi yang diubah setelah melihat hasil](#2-definisi-yang-diubah-setelah-melihat-hasil)
- [3. Arti angka keberhasilan](#3-arti-angka-keberhasilan)
- [4. Penyederhanaan model](#4-penyederhanaan-model)
- [5. Batas kontroler dan lengan](#5-batas-kontroler-dan-lengan)
- [6. Tampilan dan GUI](#6-tampilan-dan-gui)
- [7. Yang belum dikerjakan atau belum diuji](#7-yang-belum-dikerjakan-atau-belum-diuji)

## 1. Kriteria yang tidak lulus

| Kriteria | Hasil | Keterangan |
|---|---|---|
| E-Stop lengan: semua sendi < 0,02 rad/s setelah 0,5 s dan geser ≤ 5 mm | **12/15** | PID nominal gagal 2 kali, PID-fuzzy 1 kali, semuanya saat membawa 12,8 kg. Perbaikan yang dicoba (perlambatan sepanjang jalur) lebih buruk, 9/15, sehingga ditolak |
| Getaran ≤ 0,02 rad/s dengan sensor berderau (skala 4, misi pick and place) | PID nominal 5/5, **PID tinggi 0/5, PID-fuzzy 0/5** | ambang tidak dilonggarkan |
| Misi pick and place dengan sensor berderau (skala 4) | **3/5, 0/5, 0/5** (nominal, tinggi, fuzzy) | sebagian besar gagal karena syarat lekat 0,01 rad/s |
| Misi dengan objek 25,6 kg | PID nominal **15/20** | lainnya 20/20 |
| Mode kecepatan demo (1,10×) | **3/4** | transfer pertama gagal: kubus belum diam saat lengan mulai turun |

E-Stop di sini adalah pembekuan referensi oleh perangkat lunak dengan kontroler tetap aktif, **bukan** pemutusan daya. Ujung lengan masih menempuh sekitar 2,5 cm.

## 2. Definisi yang diubah setelah melihat hasil

Kriteria dibekukan sebelum pengujian, tetapi beberapa cara ukur diubah sesudah sebagian hasil terlihat. Ambang angkanya tidak diubah.

| Yang diubah | Kapan dan mengapa | Akibat |
|---|---|---|
| Produksi: kubus tidak tergeser sebelum dijepit (K4) diukur sejak lengan mulai turun, bukan sejak waktu siap menurut rencana | setelah run fungsi pertama; jendela lama ikut menghitung gerak sabuk sekitar 24 mm | **definisi lama 0/100, 0/30, 0/30; definisi baru 100/100, 30/30, 30/30** |
| Panel: lonjakan torsi saat lanjut, diubah **dua kali** dengan mengecualikan waktu di sekitar lekat/lepas | jendela lama ikut menghitung beban yang muncul dan hilang | dengan versi kedua satu kasus gagal (0,503 terhadap 0,495 N·m per ms); versi ketiga yang dipakai: 15/15 |
| Panel: pemeriksaan gerak konveyor saat E-Stop hanya untuk kubus yang tidak dipegang, dan pola rusuk sabuk diberi toleransi gerak | versi awal menandai gerak normal sebagai lompatan | versi awal ikut dicatat |
| Panel: waktu pulih dihitung sejak perintah normalisasi terakhir; lampu diperiksa juga pada keadaan TAHAN; stabilitas waktu nyata dan memori hanya dinilai pada run panjang | saat alat analisis dibuat | putusan memakai definisi baru |
| Fuzzy: syarat perubahan gain ≤ 1 mN·m hanya diukur setelah gerakan dimulai | setelah satu hasil penyetelan; pelanggaran 1,22 mN·m terjadi pada 2 ms pertama akibat satu langkah fisika tanpa torsi | c = 4 tidak gugur pada run itu |
| Fuzzy: syarat yang sama hanya berlaku di skenario pick and place penyetelan, tidak di lompatan referensi | setelah uji fungsi; pada lompatan referensi syarat itu dilanggar berapa pun nilai c | nilai di lompatan referensi hanya dilaporkan |
| Jalur MoveIt rekaman: sambungan antar-segmen 1 ms menjadi 1 µs | setelah satu run uji; 1 ms menambah lonjakan percepatan buatan | beban 25,6 kg di jalur B berubah dari "tidak lolos" menjadi "lolos" syarat torsi |

Hasil evaluasi fuzzy, parameter c, dan ambangnya **tidak** diubah setelah evaluasi.

## 3. Arti angka keberhasilan

- **100/100 dan 30/30 pada produksi kontinu, serta 60/60 pada konveyor bergantian (3 kontroler × 2 massa × 10 siklus), bersifat deterministik.** Simulasi tanpa derau yang diulang memberi hasil sama persis, dan siklusnya berulang. Angka itu uji ketahanan operasi, **bukan** estimasi peluang berhasil. Selang kepercayaan di atasnya hanya formal.
- Angka 20 pasangan acak lebih bermakna, tetapi hanya mewakili pasangan yang memenuhi aturan geometri (kemiringan gripper ≤ 3°).
- 100% pada beban sampai 19,2 kg menunjukkan kriterianya cukup longgar, bukan bahwa ketiga kontroler setara. K1–K7 juga tidak memeriksa osilasi saat objek dibawa.
- Uji beban hilang mendadak dan jalur MoveIt memakai satu run per titik.
- Perbandingan statistik pada 25,6 kg berdaya rendah (p = 0,0625).

## 4. Penyederhanaan model

- **Simulasi saja.** Tidak ada perangkat keras. Gesekan sendi hanya redaman viskos; tidak ada backlash, kelenturan, atau dinamika motor.
- **Gripper bukan jepitan.** Objek dilekatkan dengan sendi tetap pada waktu terjadwal. Gaya jepit, selip, dan gerak jari tidak disimulasikan.
- **Posisi objek diketahui.** Tidak ada kamera atau sistem penglihatan.
- **Meja putar adalah penyederhanaan.** Lengan tanpa pergelangan tidak bisa memutar jari mengikuti kubus, jadi kubus diputar ±35° di stasiun ambil. Cakram yang terlihat hanya gambar; yang memutar kubus adalah perintah kecepatan dari plugin.
- **Sabuk tidak benar-benar berjalan.** Kubus digerakkan perintah kecepatan, dan rusuk sabuk yang tampak bergerak hanya mengikuti kubus.
- **Kubus yang terlihat lebih besar dari kubus fisik.** Pada skala 4 kardus tampak 0,20 × 0,20 × 0,126 m, sedangkan benda fisiknya kubus 0,12 m. Semua hasil berlaku untuk kubus fisik. Bila kubus jatuh atau miring, gambarnya bisa tampak menembus benda lain.
- **Lantai yang terlihat bukan lantai fisik.** Pada skala 4 lantai gambar 0,70 m lebih rendah, jadi kubus yang jatuh berhenti di bidang yang tidak terlihat.
- **Tabrakan antar-link lengan tidak aktif di Gazebo.** Pencegahannya hanya lewat validasi lintasan.
- Delapan kubus dipakai berulang pada mode produksi; perpindahannya disembunyikan di dalam portal.

## 5. Batas kontroler dan lengan

- **Beban.** PID nominal mulai berosilasi pada 19,2 kg saat menahan HOME, dan jenuh pada 25,6 kg. Beban di atas 12,8 kg berada di luar rentang penyetelan. PID-fuzzy menyisakan osilasi sekitar 0,6 mm pada 25,6 kg.
- **Kestabilan PID-fuzzy tidak dibuktikan.** Analisis linear hanya berlaku untuk gain tetap; untuk fuzzy hanya ada pengamatan.
- **ω = 30 rad/s dipakai di kedua skala.** Lengan skala 4 karena itu relatif lebih cepat dikendalikan, dan kedua skala tidak sebangun sempurna.
- **Orientasi objek tidak bisa diatur.** Objek di stasiun keluar miring ±35° terhadap sabuk, dan peletakan datar butuh jarak ambil dan letak yang hampir sama.
- **Toleransi posisi objek kecil.** Pada skala 4, geseran di atas 8 mm membuat jari menumpu kubus sebelum lekat ditolak. Pada mesin nyata ini bisa merusak.
- **IK di dekat sumbu tegak.** `ik_aman()` dengan pose acuan memilih solusi terdekat dan mengabaikan permintaan siku atas. Jembatan MoveIt menolak hasil seperti itu; titik kerja proyek ini tidak terdampak.
- **Batas percepatan MoveIt.** Interpolasi di kontroler melampaui batas 10–11% (skala 1) dan 4–7% (skala 4). Pada skala 4 batasnya diturunkan dari skala 1, karena aturan aslinya tidak bisa dipenuhi.
- Satu langkah fisika pertama selalu tanpa torsi, sehingga lengan turun sedikit saat simulasi dimulai.

## 6. Tampilan dan GUI

- **Kebocoran memori GUI.** Di WSL dengan driver `d3d12`, proses jendela Gazebo bertambah sekitar 14–15 MB per detik, hampir 1 GB per menit. Dengan perender perangkat lunak memorinya rata, jadi asalnya driver grafis. Untuk demo panjang, tutup dan buka lagi Gazebo di antara sesi.
- **Kedip satu frame** setelah sekitar 3 menit sudah diperbaiki dengan mengganti jenis lampu. Pada 18 425 frame tidak ada kedip lagi, tetapi akar masalah di driver atau mesin grafis tidak diketahui, dan sesi terlama yang diukur 345 detik. Pengamatan manual pengguna selama sekitar 10 menit juga tidak menunjukkan kedip, tetapi itu dilihat dengan mata, **bukan pengukuran frame**; kedip satu frame bisa terlewat.

![Frame normal, frame berkedip, dan lampu yang dimatikan sengaja](gambar/gui_lampu_hilang.png)

- Objek tidak bisa dipilih dengan klik di sel ini, sengaja dimatikan. Di `pnp.launch.py`, `gui_lengkap:=true` mengembalikannya.
- Gedung pabrik hanya gambar, dan tidak dimuat di RViz.
- Hanya diuji pada satu laptop dengan WSL2. Hampir semua pengujian tampilan memakai GPU NVIDIA; GPU Intel hanya dicoba satu kali.
- Jendela Gazebo kadang gagal terbuka karena galat di dalam driver NVIDIA untuk WSL. Menjalankan ulang biasanya cukup.

## 7. Yang belum dikerjakan atau belum diuji

- Pembanding untuk menguji asal keunggulan fuzzy (gain tetap setara rata-rata, atau penjadwalan tanpa fuzzy).
- Penanganan panel bila audit latar menemukan jalur tidak aman: belum pernah terjadi dan belum diuji.
- Panel dengan sensor berderau.
- Uji acak panel hanya memakai PID-fuzzy.
- Animasi jari gripper.
