# Pemasangan dari nol

Panduan untuk menjalankan proyek ini di komputer lain. Bila sudah memakai Ubuntu 24.04 biasa, mulai dari [langkah 2](#2-ros-2-jazzy).

- [1. WSL2 dan Ubuntu 24.04](#1-wsl2-dan-ubuntu-2404)
- [2. ROS 2 Jazzy](#2-ros-2-jazzy)
- [3. Ambil kode](#3-ambil-kode)
- [4. Dependensi](#4-dependensi)
- [5. Build](#5-build)
- [6. GPU](#6-gpu)
- [7. Menjalankan](#7-menjalankan)
- [8. Uji otomatis](#8-uji-otomatis)
- [9. Masalah umum](#9-masalah-umum)
- [10. Yang sudah dan belum dibuktikan](#10-yang-sudah-dan-belum-dibuktikan)

**Lingkungan yang dipakai saat pengembangan:** Windows dengan WSL2, Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, GPU NVIDIA dan Intel, memori WSL sekitar 8 GB.

## 1. WSL2 dan Ubuntu 24.04

Di PowerShell sebagai administrator:

```powershell
wsl --install -d Ubuntu-24.04
```

Mulai ulang Windows bila diminta, buka **Ubuntu 24.04**, lalu buat nama pengguna dan password. Jendela Gazebo dan RViz tampil lewat WSLg, yang sudah termasuk di WSL terbaru. Perbarui dengan:

```powershell
wsl --update
```

Semua perintah berikutnya dijalankan di terminal Ubuntu.

## 2. ROS 2 Jazzy

Aktifkan repositori ROS (cara resmi ROS 2):

```bash
sudo apt update && sudo apt install -y software-properties-common curl git python3-pip && sudo add-apt-repository -y universe
```

```bash
V=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F tag_name | awk -F'"' '{print $4}') && curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/$V/ros2-apt-source_$V.noble_all.deb" && sudo dpkg -i /tmp/ros2-apt-source.deb
```

Pasang ROS 2, alat build, dan Gazebo Harmonic:

```bash
sudo apt update && sudo apt upgrade -y && sudo apt install -y ros-jazzy-desktop ros-jazzy-ros-gz ros-dev-tools mesa-utils
```

Bila perintah kedua gagal, ikuti [panduan resmi ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html).

## 3. Ambil kode

Nama dan letak folder bebas; panduan ini memakai `~/lengan_ws`.

```bash
git clone https://github.com/nathanaellpratama/lengan-robot-3dof-pick-and-place.git ~/lengan_ws
```

Simpan di dalam Ubuntu (`~`), bukan di `/mnt/c`, karena build di sana jauh lebih lambat.

## 4. Dependensi

Sekali saja per komputer:

```bash
sudo rosdep init
```

Pesan "already exists" boleh diabaikan. Lalu:

```bash
source /opt/ros/jazzy/setup.bash && rosdep update && cd ~/lengan_ws && rosdep install --from-paths src --ignore-src -y
```

Perintah itu memasang semua paket yang tercantum di `package.xml`, antara lain MoveIt 2, Pilz, `ros2_control`, `gz_ros2_control`, Qt, NumPy, SciPy, dan Matplotlib.

`scikit-fuzzy` tidak tersedia di rosdep, jadi dipasang terpisah:

```bash
pip install --user --break-system-packages scikit-fuzzy==0.5.0
```

`--break-system-packages` diperlukan karena Ubuntu 24.04 menolak `pip` di luar lingkungan virtual. Dengan `--user`, paket hanya masuk ke folder pengguna. `scikit-fuzzy` dipakai untuk membuat dan menguji tabel fuzzy; menjalankan simulasi memakai tabel yang sudah jadi.

<details>
<summary>Versi yang terbukti bekerja</summary>

| Paket | Versi |
|---|---|
| `ros-jazzy-moveit`, `ros-jazzy-pilz-industrial-motion-planner` | 2.12.4 |
| `ros-jazzy-ros2-control` | 4.50.0 |
| `ros-jazzy-effort-controllers`, `ros-jazzy-joint-state-broadcaster` | 4.43.1 |
| `ros-jazzy-gz-ros2-control` | 1.2.20 |
| `ros-jazzy-ros-gz` | 1.0.25 |
| `ros-jazzy-joint-state-publisher-gui` | 2.4.3 |
| NumPy / SciPy / Matplotlib / Pillow | 1.26.4 / 1.11.4 / 3.6.3 / 10.2.0 |
| scikit-fuzzy | 0.5.0 |

</details>

## 5. Build

```bash
cd ~/lengan_ws && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install
```

Hasil yang benar: `Summary: 10 packages finished`. Setiap terminal baru perlu memuat hasil build:

```bash
source ~/lengan_ws/install/setup.bash
```

Supaya otomatis:

```bash
echo 'source /opt/ros/jazzy/setup.bash && source ~/lengan_ws/install/setup.bash' >> ~/.bashrc
```

## 6. GPU

**WSL2 (NVIDIA, Intel, atau AMD).** Jendela Gazebo memakai GPU lewat DirectX:

```bash
echo 'export GALLIUM_DRIVER=d3d12' >> ~/.bashrc
```

Yang diperlukan hanya driver grafis Windows terbaru. Jangan memasang driver GPU di dalam Ubuntu WSL.

Bila laptop punya dua GPU, pilih salah satu dengan sebagian namanya:

```bash
echo 'export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA' >> ~/.bashrc
```

Ganti `NVIDIA` dengan `Intel` atau `AMD` bila itu GPU yang dipakai. Buka terminal baru, lalu periksa:

```bash
glxinfo -B | grep -i renderer
```

Hasil yang benar memuat `D3D12` dan nama GPU. Bila tertulis `llvmpipe`, GPU tidak terpakai.

**Ubuntu biasa (bukan WSL).** Jangan mengisi `GALLIUM_DRIVER`. Untuk Intel dan AMD, driver bawaan biasanya cukup. Untuk NVIDIA, pasang driver dengan `sudo ubuntu-drivers install`.

**Tanpa GPU yang cocok.** Gambar bisa dihitung prosesor, tetapi jauh lebih lambat:

```bash
export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe
```

Fisika dan kontroler tidak memakai GPU, jadi semua mode tanpa jendela berjalan di komputer mana pun.

## 7. Menjalankan

`LENGAN_SKALA=4` memilih lengan besar dengan sel konveyor. Tanpa itu, yang dipakai lengan kecil (skala 1). Hentikan setiap mode dengan **Ctrl-C** sebelum menjalankan yang lain.

### Panel kontrol (demo utama)

```bash
LENGAN_SKALA=4 ros2 run lengan_pnp konveyor --panel --gui
```

Tekan **START** pada lengan dan konveyor setelah lampu menara menyala kuning. Tambahkan `--otomatis` agar keduanya langsung berjalan.

Panel juga bisa diperintah dari terminal lain:

```bash
gz topic -t /panel/perintah -m gz.msgs.StringMsg -p 'data: "lengan_start"'
```

Perintah lain: `lengan_stop`, `lengan_estop`, `konv_start`, `konv_stop`, `konv_estop`, `reset`.

### Produksi kontinu dan konveyor bergantian

```bash
LENGAN_SKALA=4 ros2 run lengan_pnp konveyor --terus --gui --n 6
```

```bash
LENGAN_SKALA=4 ros2 run lengan_pnp konveyor --gui --n 2 --kontroler fuzzy --massa 12.8
```

Lintasan diperiksa dulu sebelum Gazebo terbuka: sekitar 1,5–2 menit untuk enam kubus pada `--terus`, dan sekitar 30 detik per siklus pada mode bergantian. Pilihan `--kontroler`: `pid_nominal`, `pid_tinggi`, `fuzzy`.

### RViz untuk sel konveyor

Saat konveyor berjalan, di terminal kedua:

```bash
export LENGAN_SKALA=4 ROS_DOMAIN_ID=89 && ros2 launch lengan_pnp rviz.launch.py
```

### Sel tanpa misi

Lengan hanya bertahan di HOME, untuk melihat tampilannya:

```bash
LENGAN_SKALA=4 ros2 launch lengan_pnp pnp.launch.py
```

### Kontroler saja (skala 1)

```bash
ros2 launch lengan_kontroler kontrol.launch.py
```

Di terminal kedua, kirim satu gerakan pick and place tanpa objek:

```bash
ros2 run lengan_eksperimen kirim pnp_kuintik
```

Uji berulang tanpa jendela, dengan CSV, metrik, dan grafik di `hasil/`:

```bash
ros2 run lengan_eksperimen jalankan --skenario pnp_kuintik --ulang 1
```

### MoveIt 2

```bash
ros2 launch lengan_moveit_config moveit.launch.py
```

Di terminal kedua:

```bash
ros2 run lengan_moveit misi_moveit --langsung --pipeline pilz_totg
```

### Model dan kinematika

```bash
ros2 launch lengan_description display.launch.py
```

```bash
ros2 launch lengan_kinematika demo_ik.launch.py x:=0.20 y:=0.10 z:=0.15
```

```bash
ros2 run lengan_kinematika hitung ik 0.20 0.10 0.15
```

### Eksperimen lengkap

Tidak perlu untuk demo, dan makan waktu lama.

| Eksperimen | Perintah |
|---|---|
| evaluasi tiga kontroler (123 run) | `ros2 run lengan_eksperimen evaluasi` |
| 20 pasangan pick and place | `LENGAN_SKALA=4 ros2 run lengan_pnp tahap7 --evaluasi --domain 90` |
| variasi beban | `LENGAN_SKALA=4 ros2 run lengan_pnp tahap8 --jalankan` |

Hasilnya masuk ke `hasil/` dan `docs/`, yang tidak dilacak git. Peringatan "tag ... tidak ada di klon ini" boleh diabaikan.

## 8. Uji otomatis

```bash
cd ~/lengan_ws && for p in description kinematika eksperimen moveit pnp; do python3 -m pytest -q src/lengan_$p/test || break; done
```

```bash
cd ~/lengan_ws && LENGAN_SKALA=4 python3 -m pytest -q src/lengan_pnp/test
```

```bash
cd ~/lengan_ws && colcon test --packages-select lengan_kontroler && colcon test-result --verbose
```

Hasil yang diharapkan: 6, 77, 50, 32, dan 252 uji lulus (satu dilewati) pada perintah pertama, 253 pada perintah kedua, dan 0 kegagalan pada perintah ketiga. Uji `lengan_pnp` butuh beberapa menit.

## 9. Masalah umum

Semua masalah ini pernah terjadi selama pengembangan, kecuali yang ditandai \*.

| Gejala | Penyebab dan jalan keluar |
|---|---|
| `Package 'lengan_...' not found` \* | terminal belum memuat hasil build: `source ~/lengan_ws/install/setup.bash` |
| `ModuleNotFoundError: skfuzzy` | `scikit-fuzzy` belum terpasang, lihat [langkah 4](#4-dependensi) |
| Gazebo lambat dan prosesor penuh \* | GPU tidak terpakai, periksa `glxinfo` di [langkah 6](#6-gpu) |
| Jendela Gazebo gagal terbuka dengan galat OpenGL atau `Segmentation fault` di `libnvwgf2umx.so` | kadang terjadi pada driver NVIDIA di WSL, juga pada Gazebo tanpa proyek ini. Hentikan lalu jalankan lagi. Bila terus gagal, pilih GPU lain di [langkah 6](#6-gpu), atau `wsl --shutdown` di PowerShell |
| Memori terus naik selama jendela terbuka | kebocoran driver grafis di WSL, hampir 1 GB per menit. Tutup dan buka lagi Gazebo |
| Gazebo tidak langsung terbuka | lintasan sedang diperiksa; tunggu pesan kemajuannya |
| Lengan bergerak sendiri, atau kontroler gagal dimuat | ada simulasi atau node lain yang masih hidup; kadang server Gazebo tertinggal setelah jendelanya ditutup. Periksa dengan `pgrep -af "gz sim"`, lalu hentikan dengan `kill <nomor>`. Jangan menjalankan dua launch bersamaan, terutama `pnp.launch.py` dan `moveit.launch.py` |
| Node tidak bisa berkomunikasi dengan `ROS_DOMAIN_ID` besar | pakai angka 0–101 |
| Perintah `gz topic` ke panel tidak berpengaruh | nilai `GZ_PARTITION` harus sama di kedua terminal; paling mudah tidak diisi sama sekali |
| `ros2 launch` menolak `x:=` | argumen tidak boleh kosong; isi nilainya atau hapus |
| `penanda_rviz` mencatat kode −11 saat Ctrl-C | terjadi saat berhenti, tidak memengaruhi hasil |
| Objek tidak bisa dipilih dengan klik | sengaja dimatikan. Untuk `pnp.launch.py`, tambahkan `gui_lengkap:=true` |

## 10. Yang sudah dan belum dibuktikan

**Sudah diuji**, dari klon bersih di folder lain, dengan folder pengguna kosong dan hanya `/opt/ros/jazzy` yang dimuat: build, semua uji otomatis, simulasi tanpa jendela, misi MoveIt 2, dan panel kontrol dengan jendela Gazebo pada GPU NVIDIA dan Intel di WSL. Kunci dependensi di `package.xml` dikenali rosdep untuk Ubuntu 24.04.

**Belum diuji**, karena butuh komputer baru:

- pemasangan WSL2, Ubuntu, dan ROS 2 dari nol, termasuk pengunduhan paket oleh `rosdep install`;
- GPU AMD, komputer yang hanya punya GPU Intel, dan Ubuntu tanpa WSL;
- demo panjang pada GPU Intel (hanya diuji satu transfer), dan komputer dengan memori lebih kecil atau prosesor lebih lambat;
- versi paket ROS yang lebih baru daripada tabel di langkah 4.
