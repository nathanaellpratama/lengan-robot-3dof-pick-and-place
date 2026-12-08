// Kontroler sendi lengan 3-DOF untuk ros2_control.
//
//   tau = G(q) + Kp*e + I + Kd*de,   e = q_ref - q,  de = qd_ref - qd,  I = integral(Ki*e dt)
//
// - G(q): kompensasi gravitasi dari massa lengan saja (tanpa beban), bisa dimatikan.
// - Saturasi |tau| <= tau_maks, anti-windup dengan integrasi bersyarat (clamping).
// - Suku D memakai kecepatan terukur dan kecepatan referensi analitik, bukan turunan
//   numerik error, sehingga tidak ada lonjakan saat referensi berubah.
// - Referensi: trajektori (titik posisi/kecepatan/percepatan) yang dievaluasi di dalam
//   loop ini, sinkron dengan fisika, supaya eksperimen bisa diulang persis.
// - PID dan PID-fuzzy memakai kelas ini bersama; yang berbeda HANYA fungsi tentukan_gain():
//   penentu_gain = "tetap" (gain konstan) atau "fuzzy" (gain dari tabel fuzzy, tahap 5).
// - Opsional (skenario pnp_derau): kontroler membaca posisi/kecepatan dari model sensor berderau;
//   log tetap mencatat keadaan asli simulator.
#pragma once

#include <array>
#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include "controller_interface/controller_interface.hpp"
#include "lengan_kontroler/penjadwal_fuzzy.hpp"
#include "lengan_kontroler/sensor_derau.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"

namespace lengan_kontroler
{

constexpr int N = 3;  // jumlah sendi
using Vek = std::array<double, N>;

// Satu titik trajektori: waktu relatif terhadap awal trajektori (s), posisi, kecepatan,
// percepatan. ada_acc = false -> segmen yang berakhir di titik ini diinterpolasi kubik.
struct Titik
{
  double t;
  Vek q, qd, qdd;
  bool ada_acc;
};

struct Trajektori
{
  double t_mulai;    // waktu kontroler (s sejak aktif); < 0 berarti "mulai pada update berikutnya"
  std::vector<Titik> titik;
};

// Gain satu sendi (PID tetap atau hasil penjadwalan fuzzy)
struct Gain
{
  double kp, ki, kd;
};

class KontrolerSendi : public controller_interface::ControllerInterface
{
public:
  controller_interface::CallbackReturn on_init() override;
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;
  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;
  controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;
  controller_interface::return_type update(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  // --- bagian algoritma (dipanggil dari update) ---
  bool baca_state(Vek & q, Vek & qd);
  void hitung_referensi(double t, Vek & qr, Vek & qdr);
  void hitung_referensi_dari(const std::shared_ptr<Trajektori> & tr, double t, Vek & qr,
                             Vek & qdr) const;
  Gain tentukan_gain(int j, double e, double de) const;   // satu-satunya beda PID vs fuzzy
  Vek gravitasi(const Vek & q) const;                      // G(q), massa lengan saja
  void catat_log(double t, double t_ros, const Vek & qr, const Vek & qdr, const Vek & q, const Vek & qd,
                 const Vek & tau, const Vek & tau_g, const std::array<Gain, N> & gain,
                 const Vek & q_ukur);
  bool konfigurasi_fuzzy();

  // terima trajektori dari topik (di luar loop kontrol)
  void terima_trajektori(const trajectory_msgs::msg::JointTrajectory::SharedPtr msg);

  // --- parameter ---
  std::vector<std::string> sendi_;
  Vek kp_{}, ki_{}, kd_{}, tau_maks_{};
  bool kompensasi_gravitasi_ = true;
  double g_ = 9.81, m2_ = 0.3, m3_ = 0.2, l2_ = 0.2, c2_ = 0.1, c3_ = 0.075;
  int log_setiap_ = 10;

  // penjadwal fuzzy (penentu_gain = "fuzzy")
  bool fuzzy_ = false;
  TabelFuzzy tabel_;
  Vek norm_e_{}, norm_de_{};       // E_j = c E0_j, dE_j = omega E_j
  std::array<double, 2> f_kp_{1.0, 1.0}, f_kd_{1.0, 1.0}, f_ki_{1.0, 1.0};  // batas faktor gain

  // sensor berderau (opsional)
  bool derau_ = false;
  SensorDerau sensor_;

  // --- keadaan ---
  Vek integral_{};                 // I = integral(Ki*e dt), satuan N·m
  long langkah_ = 0;               // jumlah update sejak aktif
  double dt_ = 0.001;              // periode nominal = 1 / update_rate
  Vek q_tahan_{};                  // referensi saat tidak ada trajektori
  std::shared_ptr<Trajektori> traj_;   // trajektori yang sedang dijalankan
  realtime_tools::RealtimeBuffer<std::shared_ptr<Trajektori>> traj_baru_;

  // --- log: beberapa baris per pesan, kolom lihat KOLOM_LOG di .cpp ---
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_log_;
  rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr sub_traj_;
  std_msgs::msg::Float64MultiArray pesan_log_;
  int baris_log_ = 0;
  std::chrono::steady_clock::time_point t_dinding_0_;
};

// Interpolasi satu segmen antara titik a dan b pada waktu s (0 <= s <= T).
// Kuintik bila kedua titik punya percepatan, kubik bila tidak. Rumus sama persis dengan
// lengan_kinematika/trajektori.py (dicek oleh uji tahap 4).
void interpolasi(const Titik & a, const Titik & b, double s, Vek & q, Vek & qd);

}  // namespace lengan_kontroler
