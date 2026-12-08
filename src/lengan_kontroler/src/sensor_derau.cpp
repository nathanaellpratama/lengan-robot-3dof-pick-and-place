#include "lengan_kontroler/sensor_derau.hpp"

#include <cmath>

namespace lengan_kontroler
{

void SensorDerau::atur(const ParamDerau & p)
{
  p_ = p;
  delta_ = 2.0 * M_PI / std::ldexp(1.0, p.bit);
  reset();
}

void SensorDerau::reset()
{
  for (int j = 0; j < N; ++j) {
    gen_[j].seed(static_cast<std::mt19937_64::result_type>(p_.benih + j));
    dist_[j] = std::normal_distribution<double>(0.0, p_.sigma);
  }
  q_lama_.fill(0.0);
  v_.fill(0.0);
  ada_lama_ = false;
}

void SensorDerau::ukur(const Vek & q, double dt, Vek & q_ukur, Vek & qd_ukur)
{
  for (int j = 0; j < N; ++j) {
    const double n = p_.sigma > 0.0 ? dist_[j](gen_[j]) : 0.0;
    q_ukur[j] = delta_ * std::round((q[j] + n) / delta_);
  }
  if (!ada_lama_) {          // pengukuran pertama: belum ada beda, kecepatan 0
    q_lama_ = q_ukur;
    ada_lama_ = true;
  }
  const double a = dt / (p_.tau_v + dt);
  for (int j = 0; j < N; ++j) {
    v_[j] += a * ((q_ukur[j] - q_lama_[j]) / dt - v_[j]);
    qd_ukur[j] = v_[j];
  }
  q_lama_ = q_ukur;
}

}  // namespace lengan_kontroler
