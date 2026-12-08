#include "lengan_kontroler/penjadwal_fuzzy.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>

namespace lengan_kontroler
{

bool TabelFuzzy::muat(const std::string & path, std::string & galat)
{
  std::ifstream f(path);
  if (!f) {
    galat = "tidak bisa membuka " + path;
    return false;
  }
  // format: baris komentar '#', lalu n, lalu 3 blok (kp', kd', ki') masing-masing n x n
  std::string baris;
  int n = 0;
  std::vector<double> data;
  while (std::getline(f, baris)) {
    if (baris.empty() || baris[0] == '#') continue;
    std::istringstream s(baris);
    if (n == 0) {
      s >> n;
      if (n < 2) {
        galat = "ukuran tabel tidak valid";
        return false;
      }
      data.reserve(static_cast<size_t>(3) * n * n);
      continue;
    }
    double v;
    while (s >> v) data.push_back(v);
  }
  if (n == 0 || data.size() != static_cast<size_t>(3) * n * n) {
    galat = "isi tabel tidak lengkap (" + std::to_string(data.size()) + " nilai)";
    return false;
  }
  for (double v : data) {
    if (!(v >= 0.0 && v <= 1.0)) {
      galat = "nilai tabel di luar [0, 1]";
      return false;
    }
  }
  n_ = n;
  data_ = std::move(data);
  return true;
}

std::array<double, 3> TabelFuzzy::evaluasi(double x, double z) const
{
  // indeks sel dan pecahan di dalam sel; titik grid ke-i = -1 + i*h
  const double h = 2.0 / (n_ - 1);
  auto indeks = [&](double v, int & i, double & f) {
    const double u = (std::min(std::max(v, -1.0), 1.0) + 1.0) / h;
    i = std::min(static_cast<int>(std::floor(u)), n_ - 2);
    f = u - i;
  };
  int i, j;
  double fx, fz;
  indeks(x, i, fx);
  indeks(z, j, fz);
  std::array<double, 3> k{};
  for (int o = 0; o < 3; ++o) {
    k[o] = (1 - fx) * ((1 - fz) * nilai(o, i, j) + fz * nilai(o, i, j + 1)) +
           fx * ((1 - fz) * nilai(o, i + 1, j) + fz * nilai(o, i + 1, j + 1));
  }
  return k;
}

}  // namespace lengan_kontroler
