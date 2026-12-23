# Lengan robot 3-DOF pick and place dengan PID-fuzzy (ROS 2)

Simulasi lengan robot tiga sendi yang memindahkan kubus antar-konveyor di Gazebo. Proyek ini mencakup inverse kinematics buatan sendiri, kontroler PID dan PID-fuzzy sebagai plugin C++ `ros2_control`, integrasi MoveIt 2, dan panel kontrol dengan Start, Stop, E-Stop, dan Reset.

![Sel kerja dan panel kontrol di Gazebo](media/gui_panel.png)

- **Lengan:** tiga sendi putar, dikendalikan dengan torsi pada 1 kHz, posisi ujung saja (tanpa orientasi).
- **Dua ukuran** dari satu sumber parameter: skala 1 (jangkauan 0,35 m) dan skala 4 (1,4 m, untuk sel konveyor).
- **Perbandingan yang adil:** PID dan PID-fuzzy memakai lintasan, beban, dan kompensasi gravitasi yang sama; hanya cara menentukan gain yang berbeda.
- **Simulasi saja**, tidak ada perangkat keras.

## Mulai cepat

Butuh Ubuntu 24.04 (WSL2 atau biasa) dengan ROS 2 Jazzy. Langkah dari komputer kosong ada di **[INSTALL.md](INSTALL.md)**.

```bash
git clone https://github.com/nathanaellpratama/lengan-robot-3dof-pick-and-place.git ~/lengan_ws && cd ~/lengan_ws
```

```bash
source /opt/ros/jazzy/setup.bash && rosdep install --from-paths src --ignore-src -y && pip install --user --break-system-packages scikit-fuzzy==0.5.0
```

```bash
source /opt/ros/jazzy/setup.bash && colcon build --symlink-install
```

Jalankan sel konveyor dengan panel kontrol:

```bash
source install/setup.bash && LENGAN_SKALA=4 ros2 run lengan_pnp konveyor --panel --gui
```

Tunggu lampu menara menyala kuning, lalu tekan **START** pada lengan dan konveyor. Mode lain (PID saja, MoveIt 2, RViz, produksi otomatis) ada di [INSTALL.md](INSTALL.md#7-menjalankan).

## Hasil singkat

Tidak ada kontroler yang unggul di semua ukuran:

| Ukuran (skala 4) | PID nominal | PID bergain tinggi | PID-fuzzy |
|---|---|---|---|
| galat puncak saat mengangkat 12,8 kg | 7,39 mm | **4,86 mm** | 6,01 mm |
| misi berhasil dengan 25,6 kg | 15/20 | 20/20 | 20/20 |
| getaran di bawah ambang saat sensor berderau (misi dengan objek 6,4 kg, 5 benih) | **5/5** | 0/5 | 0/5 |
| pulih ke 0,4 mm setelah beban 12,8 kg hilang | **0,215 s** | 0,409 s | 0,455 s |

![Galat terhadap beban](media/galat_vs_beban.png)

![Getaran dengan sensor berderau](media/getaran_sensor_berderau.png)

PID-fuzzy berada di tengah: lebih teliti daripada PID nominal, dan lebih tahan derau daripada PID bergain tinggi.

## Keterbatasan utama

- **E-Stop tidak lulus penuh, 12/15.** Tiga kasus saat membawa 12,8 kg masih berayun setelah 0,5 detik.
- **Gripper bukan jepitan sungguhan.** Objek dilekatkan dengan sendi tetap; gaya jepit dan selip tidak disimulasikan.
- **Uji 100/100 pada produksi bersifat deterministik.** Itu menunjukkan ketahanan operasi, bukan peluang berhasil.
- **Beberapa cara ukur diubah setelah melihat hasil.** Semuanya dicatat beserta akibatnya.
- **Memori jendela Gazebo terus tumbuh di WSL**, hampir 1 GB per menit. Buka ulang di antara demo panjang.

Daftar lengkap ada di [KETERBATASAN.md](dokumentasi/KETERBATASAN.md).

## Dokumentasi

| Dokumen | Isi |
|---|---|
| [INSTALL.md](INSTALL.md) | pemasangan dari nol, perintah tiap mode, masalah umum |
| [RANCANGAN.md](dokumentasi/RANCANGAN.md) | diagram blok, rumus, kontroler, integrasi, tabel keadaan panel |
| [HASIL_EKSPERIMEN.md](dokumentasi/HASIL_EKSPERIMEN.md) | perbandingan kontroler: beban, derau, pemulihan |
| [PERKEMBANGAN.md](dokumentasi/PERKEMBANGAN.md) | rekap tiap tahap, masalah, dan perbaikannya |
| [KETERBATASAN.md](dokumentasi/KETERBATASAN.md) | yang tidak lulus, disederhanakan, atau belum diuji |

![Lengan memegang kardus](media/sel_dekat_lengan.png)

## Susunan kode

| Paket di `src/` | Isi |
|---|---|
| `lengan_description` | model URDF/Xacro dan parameter skala |
| `lengan_kinematika` | FK, IK, dinamika, lintasan, validasi |
| `lengan_gazebo` | dunia Gazebo dan `ros2_control` |
| `lengan_kontroler` | plugin kontroler PID / PID-fuzzy (C++) |
| `lengan_eksperimen` | skenario uji, metrik, tabel fuzzy |
| `lengan_moveit_config`, `lengan_moveit` | konfigurasi MoveIt 2 dan jembatannya |
| `lengan_gripper` | plugin Gazebo untuk gripper dan konveyor (C++) |
| `lengan_pnp` | misi, konveyor, produksi, panel, tampilan sel |
| `lengan_panel` | panel kontrol di jendela Gazebo (C++/QML) |

Beberapa komentar kode menyebut berkas di `docs/`. Itu catatan kerja internal yang tidak disertakan; isinya dirangkum di `dokumentasi/`.
