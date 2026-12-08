// Uji modul tanpa ROS: penjadwal fuzzy (lookup table) dan sensor berderau.
#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <random>
#include <sstream>
#include <vector>

#include "lengan_kontroler/penjadwal_fuzzy.hpp"
#include "lengan_kontroler/sensor_derau.hpp"

using lengan_kontroler::ParamDerau;
using lengan_kontroler::SensorDerau;
using lengan_kontroler::TabelFuzzy;

namespace
{
TabelFuzzy muat_tabel()
{
  TabelFuzzy t;
  std::string galat;
  EXPECT_TRUE(t.muat(TABEL_FUZZY, galat)) << galat;
  return t;
}
}  // namespace

TEST(TabelFuzzy, TitikNolGainNominalPersis)
{
  // e = 0 dan de/dt = 0 -> kp' = 0, kd' = 0, ki' = 1 -> Kp = Kp0, Kd = Kd0, Ki = Ki0 tepat
  const auto t = muat_tabel();
  ASSERT_EQ(t.n(), 201);
  const auto k = t.evaluasi(0.0, 0.0);
  EXPECT_EQ(k[0], 0.0);
  EXPECT_EQ(k[1], 0.0);
  EXPECT_EQ(k[2], 1.0);
  // pemetaan ke gain (sama dengan tentukan_gain di plugin)
  const double kp0 = 45.31, kd0 = 1.46, ki0 = 453.1;
  EXPECT_EQ(kp0 * (1.0 + (1.5 - 1.0) * k[0]), kp0);
  EXPECT_EQ(kd0 * (1.0 + (2.0 - 1.0) * k[1]), kd0);
  EXPECT_EQ(ki0 * (0.5 + (1.0 - 0.5) * k[2]), ki0);
}

TEST(TabelFuzzy, SelaluDalamBatas)
{
  const auto t = muat_tabel();
  std::mt19937_64 g(5);
  std::uniform_real_distribution<double> u(-3.0, 3.0);
  for (int i = 0; i < 200000; ++i) {
    const auto k = t.evaluasi(u(g), u(g));
    for (double v : k) {
      ASSERT_GE(v, 0.0);
      ASSERT_LE(v, 1.0);
    }
  }
}

TEST(TabelFuzzy, SamaDenganPythonDanDekatSkfuzzy)
{
  // file: x z skfuzzy(kp kd ki) bilinear_python(kp kd ki), dibuat dari fuzzy.py
  const auto t = muat_tabel();
  std::ifstream f(TITIK_UJI);
  ASSERT_TRUE(f.good());
  std::string baris;
  int n = 0;
  double maks_py = 0.0, maks_sk = 0.0;
  while (std::getline(f, baris)) {
    if (baris.empty() || baris[0] == '#') continue;
    std::istringstream s(baris);
    double x, z, sk[3], py[3];
    s >> x >> z >> sk[0] >> sk[1] >> sk[2] >> py[0] >> py[1] >> py[2];
    const auto k = t.evaluasi(x, z);
    for (int o = 0; o < 3; ++o) {
      maks_py = std::max(maks_py, std::abs(k[o] - py[o]));
      maks_sk = std::max(maks_sk, std::abs(k[o] - sk[o]));
    }
    ++n;
  }
  EXPECT_GT(n, 300);
  EXPECT_LE(maks_py, 1e-15) << "C++ vs Python bilinear";
  EXPECT_LT(maks_sk, 0.01) << "C++ lookup vs skfuzzy langsung";
  std::printf("titik uji %d: |C++ - Python| maks %.3g, |C++ - skfuzzy| maks %.3g\n", n, maks_py, maks_sk);
}

TEST(TabelFuzzy, FileTidakAdaDitolak)
{
  TabelFuzzy t;
  std::string galat;
  EXPECT_FALSE(t.muat("/tidak/ada.txt", galat));
  EXPECT_FALSE(t.siap());
}

TEST(SensorDerau, KuantisasiDanDeterministik)
{
  ParamDerau p;   // 14 bit, sigma 0.1 mrad, tau_v 5 ms, benih 2026
  SensorDerau a, b;
  a.atur(p);
  b.atur(p);
  const double D = 2.0 * M_PI / 16384.0;
  EXPECT_DOUBLE_EQ(a.resolusi(), D);
  SensorDerau::Vek qa{}, va{}, qb{}, vb{};
  double jumlah = 0.0, jumlah2 = 0.0;
  const int n = 20000;
  for (int k = 0; k < n; ++k) {
    const SensorDerau::Vek q{0.1, 0.5 + 1e-5 * k, -1.0};
    a.ukur(q, 0.001, qa, va);
    b.ukur(q, 0.001, qb, vb);
    for (int j = 0; j < 3; ++j) {
      EXPECT_EQ(qa[j], qb[j]);                                         // benih sama -> deret sama
      EXPECT_NEAR(std::remainder(qa[j], D), 0.0, 1e-12);               // kelipatan resolusi
      EXPECT_LE(std::abs(qa[j] - q[j]), D / 2 + 6 * p.sigma);
    }
    const double e = qa[0] - 0.1;
    jumlah += e;
    jumlah2 += e * e;
  }
  // galat posisi vs nilai harapan analitik: P(sel k) = Phi((k+1/2)D - q) - Phi((k-1/2)D - q).
  // sigma < D, jadi derau tidak meratakan kuantisasi: rata-rata punya bias yang bergantung pada
  // letak q di dalam sel (perilaku encoder yang benar, bukan galat kode)
  auto Phi = [&](double x) { return 0.5 * std::erfc(-x / (p.sigma * std::sqrt(2.0))); };
  double m1 = 0.0, m2 = 0.0;
  for (int k = -50; k <= 50; ++k) {
    const double qk = (std::round(0.1 / D) + k) * D;
    const double pk = Phi(qk + D / 2 - 0.1) - Phi(qk - D / 2 - 0.1);
    m1 += pk * (qk - 0.1);
    m2 += pk * (qk - 0.1) * (qk - 0.1);
  }
  const double rata = jumlah / n, std_ = std::sqrt(jumlah2 / n - rata * rata);
  const double std_teori = std::sqrt(m2 - m1 * m1);
  EXPECT_NEAR(rata, m1, 4 * std_teori / std::sqrt(n));
  EXPECT_NEAR(std_, std_teori, 0.05 * std_teori);
  std::printf("q = 0.1: galat posisi rata %.3g (teori %.3g), std %.3g (teori %.3g) rad\n", rata, m1,
              std_, std_teori);
  // kecepatan: masukan ramp 0.01 rad/s pada sendi 2 -> rata-rata kecepatan terukur 0.01
  a.reset();
  double vsum = 0.0;
  for (int k = 0; k < n; ++k) {
    a.ukur({0.0, 0.5 + 1e-5 * k, 0.0}, 0.001, qa, va);
    if (k >= 1000) vsum += va[1];
  }
  EXPECT_NEAR(vsum / (n - 1000), 0.01, 1e-3);
}

TEST(SensorDerau, TanpaDerauTanpaLag)
{
  ParamDerau p;
  p.sigma = 0.0;
  SensorDerau s;
  s.atur(p);
  SensorDerau::Vek qu{}, vu{};
  const double D = s.resolusi();
  s.ukur({3 * D, -5 * D, 0.0}, 0.001, qu, vu);
  EXPECT_DOUBLE_EQ(qu[0], 3 * D);
  EXPECT_DOUBLE_EQ(qu[1], -5 * D);
  EXPECT_EQ(vu[0], 0.0);   // pengukuran pertama: kecepatan 0
}
