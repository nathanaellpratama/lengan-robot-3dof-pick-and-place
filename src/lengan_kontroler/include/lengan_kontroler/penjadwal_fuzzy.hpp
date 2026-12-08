// Penjadwal gain fuzzy (tahap 5): lookup table hasil skfuzzy + interpolasi bilinear.
//
// Tabel dibuat oleh lengan_eksperimen/fuzzy.py (Mamdani min-max, centroid, dinormalisasi ke
// [0, 1]) pada grid n x n di e~, de~ in [-1, 1] dan disimpan di config/fuzzy_tabel.txt.
// Di sini hanya dibaca dan diinterpolasi; algoritma interpolasi sama persis dengan
// fuzzy.interpolasi() di Python (dicek oleh uji).
//
// Tanpa ROS, supaya bisa diuji dengan gtest.
#pragma once

#include <array>
#include <string>
#include <vector>

namespace lengan_kontroler
{

class TabelFuzzy
{
public:
  // Baca file tabel. Mengembalikan false (dan alasan di 'galat') bila gagal.
  bool muat(const std::string & path, std::string & galat);

  // (kp', kd', ki') di [0, 1] untuk e~ = x, de~ = z (dipotong ke [-1, 1]).
  std::array<double, 3> evaluasi(double x, double z) const;

  int n() const { return n_; }
  bool siap() const { return n_ >= 2; }

private:
  double nilai(int k, int i, int j) const
  {
    return data_[(static_cast<size_t>(k) * n_ + i) * n_ + j];
  }
  int n_ = 0;
  std::vector<double> data_;   // [output][i e~][j de~]
};

}  // namespace lengan_kontroler
