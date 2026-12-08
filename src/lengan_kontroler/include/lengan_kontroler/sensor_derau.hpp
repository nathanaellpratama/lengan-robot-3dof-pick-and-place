// Model sensor berderau untuk skenario pnp_derau (tahap 5, nilai dibekukan di docs):
//
//   q^_k  = D * round((q_k + n_k) / D),   D = 2 pi / 2^bit,   n_k ~ N(0, sigma^2)
//   qd^_k = qd^_{k-1} + T/(tau_v + T) * ((q^_k - q^_{k-1}) / T - qd^_{k-1})
//
// Encoder absolut 'bit' bit + derau Gaussian, kecepatan dari beda mundur posisi terkuantisasi
// lalu tapis lolos-rendah orde 1. Benih tetap (satu generator per sendi) sehingga deretan
// derau sama di setiap run dan untuk setiap kontroler.
//
// Tanpa ROS, supaya bisa diuji dengan gtest.
#pragma once

#include <array>
#include <random>

namespace lengan_kontroler
{

struct ParamDerau
{
  int bit = 14;
  double sigma = 1.0e-4;   // rad
  double tau_v = 0.005;    // s
  long benih = 2026;
};

class SensorDerau
{
public:
  static constexpr int N = 3;
  using Vek = std::array<double, N>;

  void atur(const ParamDerau & p);
  void reset();   // ulang generator dari benih, lupakan pengukuran sebelumnya
  // q: posisi asli; dt: periode sampling. Hasil: posisi dan kecepatan terukur.
  void ukur(const Vek & q, double dt, Vek & q_ukur, Vek & qd_ukur);
  double resolusi() const { return delta_; }

private:
  ParamDerau p_;
  double delta_ = 0.0;
  std::array<std::mt19937_64, N> gen_;
  std::array<std::normal_distribution<double>, N> dist_;
  Vek q_lama_{}, v_{};
  bool ada_lama_ = false;
};

}  // namespace lengan_kontroler
