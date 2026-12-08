// Implementasi KontrolerSendi. Alur tiap langkah fisika (1 ms), lihat update():
//   1. baca q, qd           2. referensi qr, qdr dari trajektori
//   3. error e, de          4. gain (tetap untuk PID; nanti fuzzy)
//   5. G(q)                 6. PID + saturasi + anti-windup
//   7. tulis torsi          8. log
#include "lengan_kontroler/kontroler_sendi.hpp"

#include <algorithm>
#include <cmath>

#include "pluginlib/class_list_macros.hpp"

namespace lengan_kontroler
{

using controller_interface::CallbackReturn;
using controller_interface::InterfaceConfiguration;
using controller_interface::interface_configuration_type;

// Kolom log (satu baris per langkah):
//   t (waktu kontroler, s sejak aktif), t_dinding (s sejak aktif), t_ros (label waktu ROS dari
//   controller_manager, hanya untuk pemeriksaan), qr[3], qdr[3], q[3], qd[3], tau[3], tau_g[3],
//   integral[3], kp[3], ki[3], kd[3]
constexpr int KOLOM_LOG = 3 + 10 * N;  // 3 waktu + 7 vektor + 3 gain

// ---------------------------------------------------------------- interpolasi trajektori
void interpolasi(const Titik & a, const Titik & b, double s, Vek & q, Vek & qd)
{
  const double T = b.t - a.t;
  for (int j = 0; j < N; ++j) {
    const double h = b.q[j] - a.q[j], v0 = a.qd[j], v1 = b.qd[j];
    double c2, c3, c4 = 0.0, c5 = 0.0;
    if (a.ada_acc && b.ada_acc) {
      // kuintik: posisi, kecepatan, percepatan cocok di kedua ujung
      const double a0 = a.qdd[j], a1 = b.qdd[j];
      c2 = a0 / 2.0;
      c3 = (20 * h - (8 * v1 + 12 * v0) * T - (3 * a0 - a1) * T * T) / (2 * std::pow(T, 3));
      c4 = (-30 * h + (14 * v1 + 16 * v0) * T + (3 * a0 - 2 * a1) * T * T) / (2 * std::pow(T, 4));
      c5 = (12 * h - 6 * (v1 + v0) * T + (a1 - a0) * T * T) / (2 * std::pow(T, 5));
    } else {
      // kubik: posisi dan kecepatan cocok di kedua ujung
      c2 = (3 * h - (2 * v0 + v1) * T) / (T * T);
      c3 = (-2 * h + (v0 + v1) * T) / std::pow(T, 3);
    }
    q[j] = a.q[j] + v0 * s + c2 * s * s + c3 * std::pow(s, 3) + c4 * std::pow(s, 4) +
           c5 * std::pow(s, 5);
    qd[j] = v0 + 2 * c2 * s + 3 * c3 * s * s + 4 * c4 * std::pow(s, 3) + 5 * c5 * std::pow(s, 4);
  }
}

// ---------------------------------------------------------------- siklus hidup
CallbackReturn KontrolerSendi::on_init()
{
  // Nilai bawaan; nilai sebenarnya dari config/kontroler.yaml
  auto_declare<std::vector<std::string>>("joints", {"joint1", "joint2", "joint3"});
  auto_declare<std::string>("penentu_gain", "tetap");
  auto_declare<std::vector<double>>("kp", {0.0, 0.0, 0.0});
  auto_declare<std::vector<double>>("ki", {0.0, 0.0, 0.0});
  auto_declare<std::vector<double>>("kd", {0.0, 0.0, 0.0});
  auto_declare<std::vector<double>>("tau_maks", {5.0, 5.0, 5.0});
  auto_declare<bool>("kompensasi_gravitasi", true);
  auto_declare<double>("gravitasi.g", 9.81);
  auto_declare<double>("gravitasi.m2", 0.3);
  auto_declare<double>("gravitasi.m3", 0.2);
  auto_declare<double>("gravitasi.l2", 0.2);
  auto_declare<double>("gravitasi.c2", 0.1);
  auto_declare<double>("gravitasi.c3", 0.075);
  auto_declare<int>("log_setiap", 10);
  return CallbackReturn::SUCCESS;
}

CallbackReturn KontrolerSendi::on_configure(const rclcpp_lifecycle::State &)
{
  auto node = get_node();
  sendi_ = node->get_parameter("joints").as_string_array();
  if (sendi_.size() != N) {
    RCLCPP_ERROR(node->get_logger(), "parameter 'joints' harus berisi %d sendi", N);
    return CallbackReturn::ERROR;
  }
  if (node->get_parameter("penentu_gain").as_string() != "tetap") {
    RCLCPP_ERROR(node->get_logger(), "penentu_gain '%s' belum ada (tahap 4: 'tetap')",
                 node->get_parameter("penentu_gain").as_string().c_str());
    return CallbackReturn::ERROR;
  }
  // salin vektor parameter ke array 3 elemen
  auto ambil = [&](const std::string & nama, Vek & tujuan) {
    auto v = node->get_parameter(nama).as_double_array();
    if (v.size() != N) return false;
    std::copy(v.begin(), v.end(), tujuan.begin());
    return true;
  };
  if (!ambil("kp", kp_) || !ambil("ki", ki_) || !ambil("kd", kd_) || !ambil("tau_maks", tau_maks_)) {
    RCLCPP_ERROR(node->get_logger(), "kp, ki, kd, tau_maks harus berisi %d nilai", N);
    return CallbackReturn::ERROR;
  }
  kompensasi_gravitasi_ = node->get_parameter("kompensasi_gravitasi").as_bool();
  g_ = node->get_parameter("gravitasi.g").as_double();
  m2_ = node->get_parameter("gravitasi.m2").as_double();
  m3_ = node->get_parameter("gravitasi.m3").as_double();
  l2_ = node->get_parameter("gravitasi.l2").as_double();
  c2_ = node->get_parameter("gravitasi.c2").as_double();
  c3_ = node->get_parameter("gravitasi.c3").as_double();
  log_setiap_ = std::max(1, static_cast<int>(node->get_parameter("log_setiap").as_int()));

  pub_log_ = node->create_publisher<std_msgs::msg::Float64MultiArray>(
    "~/log", rclcpp::QoS(1000).reliable());
  pesan_log_.data.assign(static_cast<size_t>(KOLOM_LOG * log_setiap_), 0.0);
  sub_traj_ = node->create_subscription<trajectory_msgs::msg::JointTrajectory>(
    "~/trajektori", rclcpp::QoS(10).reliable(),
    [this](const trajectory_msgs::msg::JointTrajectory::SharedPtr msg) { terima_trajektori(msg); });

  RCLCPP_INFO(node->get_logger(),
              "kp=[%.3g %.3g %.3g] ki=[%.3g %.3g %.3g] kd=[%.3g %.3g %.3g] G(q)=%s",
              kp_[0], kp_[1], kp_[2], ki_[0], ki_[1], ki_[2], kd_[0], kd_[1], kd_[2],
              kompensasi_gravitasi_ ? "aktif" : "mati");
  return CallbackReturn::SUCCESS;
}

InterfaceConfiguration KontrolerSendi::command_interface_configuration() const
{
  InterfaceConfiguration c{interface_configuration_type::INDIVIDUAL, {}};
  for (const auto & s : sendi_) c.names.push_back(s + "/effort");
  return c;
}

InterfaceConfiguration KontrolerSendi::state_interface_configuration() const
{
  // urutan: posisi semua sendi, lalu kecepatan semua sendi
  InterfaceConfiguration c{interface_configuration_type::INDIVIDUAL, {}};
  for (const auto & s : sendi_) c.names.push_back(s + "/position");
  for (const auto & s : sendi_) c.names.push_back(s + "/velocity");
  return c;
}

CallbackReturn KontrolerSendi::on_activate(const rclcpp_lifecycle::State &)
{
  // Tahan pose saat ini mulai dari update pertama (tidak ada jeda tanpa torsi)
  Vek q, qd;
  if (!baca_state(q, qd)) return CallbackReturn::ERROR;
  q_tahan_ = q;
  integral_.fill(0.0);
  langkah_ = 0;
  dt_ = 1.0 / static_cast<double>(get_update_rate());
  // Tulis G(q) sejak aktivasi. Catatan: gz_ros2_control menulis perintah ke fisika SEBELUM
  // update kontroler, sehingga satu langkah fisika pertama setelah pause dilepas tetap tanpa
  // torsi (lengan sempat mendapat kecepatan ~0.045 rad/s pada sendi bahu, lalu dikoreksi PID).
  const Vek tg = kompensasi_gravitasi_ ? gravitasi(q) : Vek{};
  for (int j = 0; j < N; ++j) (void)command_interfaces_[j].set_value(tg[j]);
  traj_.reset();
  traj_baru_.writeFromNonRT(nullptr);
  baris_log_ = 0;
  t_dinding_0_ = std::chrono::steady_clock::now();
  RCLCPP_INFO(get_node()->get_logger(), "aktif, menahan q = [%.4f %.4f %.4f]", q[0], q[1], q[2]);
  return CallbackReturn::SUCCESS;
}

CallbackReturn KontrolerSendi::on_deactivate(const rclcpp_lifecycle::State &)
{
  for (auto & ci : command_interfaces_) (void)ci.set_value(0.0);
  return CallbackReturn::SUCCESS;
}

// ---------------------------------------------------------------- loop kontrol
controller_interface::return_type KontrolerSendi::update(
  const rclcpp::Time & time, const rclcpp::Duration & period)
{
  // Waktu kontroler = jumlah langkah x periode nominal. Argumen 'time' tidak dipakai karena
  // berasal dari /clock yang asinkron (labelnya kadang meleset 1 ms walaupun tiap update
  // tetap tepat satu langkah fisika). Dengan cara ini referensi dan integral deterministik.
  (void)period;
  const double dt = dt_;
  const double t = static_cast<double>(++langkah_) * dt;

  // 1. baca state
  Vek q, qd;
  if (!baca_state(q, qd)) return controller_interface::return_type::ERROR;

  // 2. referensi
  Vek qr, qdr;
  hitung_referensi(t, qr, qdr);

  Vek tau{}, tau_g{};
  std::array<Gain, N> gain{};
  // 5. kompensasi gravitasi (massa lengan saja)
  if (kompensasi_gravitasi_) tau_g = gravitasi(q);

  for (int j = 0; j < N; ++j) {
    // 3. error posisi dan error kecepatan (tanpa turunan numerik)
    const double e = qr[j] - q[j];
    const double de = qdr[j] - qd[j];

    // 4. gain
    gain[j] = tentukan_gain(j, e, de);

    // 6. PID + saturasi + anti-windup (integrasi bersyarat)
    const double i_calon = integral_[j] + gain[j].ki * e * dt;
    const double u_calon = tau_g[j] + gain[j].kp * e + i_calon + gain[j].kd * de;
    const double u_sat = std::clamp(u_calon, -tau_maks_[j], tau_maks_[j]);
    // integral hanya diperbarui bila keluaran tidak jenuh, atau bila error justru
    // mendorong keluaran keluar dari kejenuhan
    if (u_sat == u_calon || e * u_calon < 0.0) integral_[j] = i_calon;
    const double u = tau_g[j] + gain[j].kp * e + integral_[j] + gain[j].kd * de;
    tau[j] = std::clamp(u, -tau_maks_[j], tau_maks_[j]);

    // 7. tulis torsi
    if (!command_interfaces_[j].set_value(tau[j])) {
      RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                           "gagal menulis torsi %s", sendi_[j].c_str());
    }
  }

  // 8. log
  catat_log(t, time.seconds(), qr, qdr, q, qd, tau, tau_g, gain);
  return controller_interface::return_type::OK;
}

bool KontrolerSendi::baca_state(Vek & q, Vek & qd)
{
  for (int j = 0; j < N; ++j) {
    auto p = state_interfaces_[j].get_optional();
    auto v = state_interfaces_[N + j].get_optional();
    if (!p || !v) return false;
    q[j] = *p;
    qd[j] = *v;
  }
  return true;
}

void KontrolerSendi::hitung_referensi(double t, Vek & qr, Vek & qdr)
{
  // Ambil trajektori baru bila ada. Sebelum waktunya mulai, tahan referensi terakhir.
  auto baru = *traj_baru_.readFromRT();
  if (baru && baru != traj_) {
    Vek qr_lama, qdr_lama;
    hitung_referensi_dari(traj_, t, qr_lama, qdr_lama);
    q_tahan_ = qr_lama;
    if (baru->t_mulai < 0.0) baru->t_mulai = t;
    traj_ = baru;
  }
  hitung_referensi_dari(traj_, t, qr, qdr);
}

void KontrolerSendi::hitung_referensi_dari(
  const std::shared_ptr<Trajektori> & tr, double t, Vek & qr, Vek & qdr) const
{
  qdr.fill(0.0);
  if (!tr || t < tr->t_mulai) {
    qr = q_tahan_;
    return;
  }
  const auto & p = tr->titik;
  const double s = t - tr->t_mulai;
  if (s >= p.back().t) {          // sudah selesai: tahan titik terakhir
    qr = p.back().q;
    return;
  }
  // cari segmen [p[k], p[k+1]] yang memuat s (titik pertama selalu t = 0)
  size_t k = 0;
  while (k + 2 < p.size() && s >= p[k + 1].t) ++k;
  interpolasi(p[k], p[k + 1], s - p[k].t, qr, qdr);
}

Gain KontrolerSendi::tentukan_gain(int j, double /*e*/, double /*de*/) const
{
  // PID: gain tetap. Tahap 5 (PID-fuzzy) mengganti HANYA fungsi ini dengan
  // penjadwalan gain dari tabel fuzzy berdasarkan e dan de.
  return Gain{kp_[j], ki_[j], kd_[j]};
}

Vek KontrolerSendi::gravitasi(const Vek & q) const
{
  // G(q) = dV/dq, V = energi potensial link2 dan link3 (link1 berputar di sumbu tegak)
  //   G1 = 0
  //   G2 = g [ m2 c2 cos q2 + m3 (l2 cos q2 + c3 cos(q2+q3)) ]
  //   G3 = g m3 c3 cos(q2+q3)
  const double k2 = std::cos(q[1]), k23 = std::cos(q[1] + q[2]);
  return Vek{0.0, g_ * (m2_ * c2_ * k2 + m3_ * (l2_ * k2 + c3_ * k23)), g_ * m3_ * c3_ * k23};
}

void KontrolerSendi::catat_log(
  double t, double t_ros, const Vek & qr, const Vek & qdr, const Vek & q, const Vek & qd, const Vek & tau,
  const Vek & tau_g, const std::array<Gain, N> & gain)
{
  // Beberapa baris dikumpulkan lalu dikirim sekaligus (mis. 10 baris = 100 pesan/s).
  // Catatan: publish di dalam update tidak real-time-safe; cukup untuk simulasi.
  double * b = pesan_log_.data.data() + static_cast<size_t>(baris_log_ * KOLOM_LOG);
  const double t_dinding =
    std::chrono::duration<double>(std::chrono::steady_clock::now() - t_dinding_0_).count();
  int i = 0;
  b[i++] = t;
  b[i++] = t_dinding;
  b[i++] = t_ros;
  const std::array<const Vek *, 7> vek{&qr, &qdr, &q, &qd, &tau, &tau_g, &integral_};
  for (const Vek * v : vek)
    for (int j = 0; j < N; ++j) b[i++] = (*v)[j];
  for (int j = 0; j < N; ++j) b[i++] = gain[j].kp;
  for (int j = 0; j < N; ++j) b[i++] = gain[j].ki;
  for (int j = 0; j < N; ++j) b[i++] = gain[j].kd;
  if (++baris_log_ == log_setiap_) {
    pub_log_->publish(pesan_log_);
    baris_log_ = 0;
  }
}

// ---------------------------------------------------------------- penerimaan trajektori
void KontrolerSendi::terima_trajektori(const trajectory_msgs::msg::JointTrajectory::SharedPtr msg)
{
  auto log = get_node()->get_logger();
  // urutan sendi pada pesan boleh berbeda; petakan ke urutan kontroler
  std::array<int, N> idx{};
  if (msg->joint_names.size() != N) {
    RCLCPP_ERROR(log, "trajektori ditolak: harus %d sendi", N);
    return;
  }
  for (int j = 0; j < N; ++j) {
    auto it = std::find(msg->joint_names.begin(), msg->joint_names.end(), sendi_[j]);
    if (it == msg->joint_names.end()) {
      RCLCPP_ERROR(log, "trajektori ditolak: sendi %s tidak ada", sendi_[j].c_str());
      return;
    }
    idx[j] = static_cast<int>(it - msg->joint_names.begin());
  }
  if (msg->points.empty()) {
    RCLCPP_ERROR(log, "trajektori ditolak: tidak ada titik");
    return;
  }
  auto tr = std::make_shared<Trajektori>();
  const rclcpp::Time stamp(msg->header.stamp, RCL_ROS_TIME);
  // header.stamp = waktu KONTROLER (detik sejak kontroler aktif) kapan trajektori mulai;
  // 0 berarti mulai pada update berikutnya
  tr->t_mulai = (stamp.nanoseconds() == 0) ? -1.0 : stamp.seconds();
  double t_lalu = -1.0;
  for (const auto & p : msg->points) {
    Titik ti{};
    ti.t = rclcpp::Duration(p.time_from_start).seconds();
    if (p.positions.size() != N || (!p.velocities.empty() && p.velocities.size() != N) ||
        (!p.accelerations.empty() && p.accelerations.size() != N) || ti.t <= t_lalu ||
        (t_lalu < 0.0 && ti.t != 0.0))
    {
      RCLCPP_ERROR(log, "trajektori ditolak: titik tidak valid (ukuran/waktu; titik pertama t=0)");
      return;
    }
    ti.ada_acc = !p.accelerations.empty();
    for (int j = 0; j < N; ++j) {
      ti.q[j] = p.positions[idx[j]];
      ti.qd[j] = p.velocities.empty() ? 0.0 : p.velocities[idx[j]];
      ti.qdd[j] = ti.ada_acc ? p.accelerations[idx[j]] : 0.0;
    }
    tr->titik.push_back(ti);
    t_lalu = ti.t;
  }
  traj_baru_.writeFromNonRT(tr);
  RCLCPP_INFO(log, "trajektori diterima: %zu titik, durasi %.3f s, mulai %s", tr->titik.size(),
              tr->titik.back().t, tr->t_mulai < 0 ? "segera" : "pada stamp");
}

}  // namespace lengan_kontroler

PLUGINLIB_EXPORT_CLASS(lengan_kontroler::KontrolerSendi, controller_interface::ControllerInterface)
