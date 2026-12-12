// Gyroscope calibration using gravity-direction transitions between rests.
#include "imu.hpp"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <stdexcept>

namespace imu {
namespace {
using std::runtime_error;
struct Pose {
  V direction{}, bias{};
  size_t middle;
};
using Poses = std::vector<Pose>;
using Residual = std::vector<V>;
constexpr V identity = {1, 1, 1};
double dot(const V &a, const V &b) {
  return std::inner_product(a.begin(), a.end(), b.begin(), 0.);
}
double median(std::vector<double> values) {
  auto m = values.begin() + values.size() / 2;
  std::nth_element(values.begin(), m, values.end());
  return *m;
}
Poses poses(const Log &log, bool train) {
  auto &rows = log.rows;
  if (rows.size() < 2)
    throw runtime_error("too few IMU samples");
  std::vector<double> times;
  for (size_t i = 1; i < rows.size(); i++)
    times.push_back(rows[i].time - rows[i - 1].time);
  double step = median(times);
  for (double dt : times)
    if (!(dt >= .5 * step && dt <= 1.5 * step))
      throw runtime_error("gap or irregular IMU timing");
  Poses out;
  for (auto &segment : rests(log)) {
    // Crop edges so slow starts/stops contribute minimally to the rests.
    auto trim = (segment.end - segment.first) / 4;
    auto first = segment.first + trim, end = segment.end - trim;
    Pose p{};
    p.middle = first + (end - first) / 2;
    for (size_t i = first; i < end; i++)
      for (int j = 0; j < 3; j++) {
        p.direction[j] += rows[i].a[j] / (end - first);
        p.bias[j] += rows[i].w[j] / (end - first);
      }
    double magnitude = norm(p.direction);
    if (std::abs(magnitude - 9.80665) > .2)
      throw runtime_error("check accelerometer calibration and m/s^2 units");
    for (auto &v : p.direction)
      v /= magnitude;
    out.push_back(p);
  }
  if (out.size() < (train ? 8u : 3u))
    throw runtime_error(
        "need 8 train and 3 test rests, each detected for at least one second");
  return out;
}
V biasFromTrain(const Poses &data) {
  V result;
  for (int j = 0; j < 3; j++) {
    std::vector<double> samples;
    for (auto &p : data)
      samples.push_back(p.bias[j]);
    result[j] = median(samples);
  }
  return result;
}
Residual integrate(const Log &log, const Poses &data, V bias, V gains) {
  Residual error;
  for (size_t i = 1; i < data.size(); i++) {
    auto &a = data[i - 1];
    auto &b = data[i];
    V v = a.direction;
    for (size_t k = a.middle; k < b.middle; k++) {
      auto &row = log.rows[k];
      V w = row.w;
      double dt = log.rows[k + 1].time - row.time;
      for (int j = 0; j < 3; j++)
        w[j] = (w[j] - bias[j]) / gains[j];
      if (!(norm(w) * dt < .5))
        throw runtime_error(
            "large angular step: check time, units, clipping or sample rate");
      advanceGravity(v, w, dt);
    }
    for (int j = 0; j < 3; j++)
      v[j] -= b.direction[j];
    error.push_back(v);
  }
  return error;
}
double tiltRMSE(const Residual &error) {
  double sum = 0;
  for (auto &r : error) {
    // Unit-vector chord length is twice the sine of half the angle.
    double angle = 2 * std::asin(std::min(1., norm(r) * .5));
    sum += angle * angle;
  }
  return std::sqrt(sum / error.size()) * 180 / std::acos(-1.);
}
// A positive lower eigenvalue screens single-axis or nearly redundant motion.
// Applying Cholesky to A - epsilon I checks all three eigenvalues at once.
void checkRank(M a) {
  double trace = a[0][0] + a[1][1] + a[2][2];
  for (int i = 0; i < 3; i++)
    a[i][i] -= .001 * trace;
  for (int j = 0; j < 3; j++) {
    if (!(a[j][j] > 1e-10 && std::isfinite(a[j][j])))
      throw runtime_error(
          "insufficient three-axis rotations or tilt sensitivity");
    for (int k = j + 1; k < 3; k++)
      for (int l = j + 1; l < 3; l++)
        a[k][l] -= a[k][j] * a[j][l] / a[j][j];
  }
}
void checkMotion(const Log &log, const Poses &data, V bias) {
  M gram{};
  double sum = 0;
  for (size_t i = data.front().middle; i < data.back().middle; i++) {
    V w = log.rows[i].w;
    for (int j = 0; j < 3; j++)
      w[j] -= bias[j];
    double dt = log.rows[i + 1].time - log.rows[i].time;
    for (int j = 0; j < 3; j++)
      for (int k = 0; k < 3; k++)
        gram[j][k] += dt * w[j] * w[k];
  }
  for (size_t i = 1; i < data.size(); i++) {
    V step = data[i].direction;
    for (int j = 0; j < 3; j++)
      step[j] -= data[i - 1].direction[j];
    sum += norm(step);
  }
  if (sum < .25 * (data.size() - 1))
    throw runtime_error("need larger changes in gravity direction");
  checkRank(gram);
}
constexpr double threshold = .02;
double cost(const Residual &r) {
  double value = 0;
  for (auto &v : r) {
    double e = norm(v);
    value += e > threshold ? threshold * (2 * e - threshold) : e * e;
  }
  return value;
}
V step(M a, V b, double lambda) {
  for (int i = 0; i < 3; i++)
    a[i][i] *= 1 + lambda;
  for (int i = 0; i < 3; i++) {
    for (int j = i + 1; j < 3; j++) {
      double c = a[j][i] / a[i][i];
      for (int k = i; k < 3; k++)
        a[j][k] -= c * a[i][k];
      b[j] -= c * b[i];
    }
  }
  for (int j = 2; j >= 0; j--) {
    for (int k = j + 1; k < 3; k++)
      b[j] -= a[j][k] * b[k];
    b[j] /= a[j][j];
  }
  return b;
}
V fitGains(const Log &log, const Poses &data, V bias) {
  checkMotion(log, data, bias);
  V gains = identity;
  double lambda = .001;
  auto r = integrate(log, data, bias, gains);
  for (int iter = 0; iter < 25; iter++) {
    constexpr double delta = 1e-5;
    std::array<Residual, 3> jac;
    for (int k = 0; k < 3; k++) {
      V perturbed = gains;
      perturbed[k] += delta;
      jac[k] = integrate(log, data, bias, perturbed);
      for (size_t i = 0; i < r.size(); i++)
        for (int j = 0; j < 3; j++)
          jac[k][i][j] = (jac[k][i][j] - r[i][j]) / delta;
    }
    M h{};
    V b{};
    for (size_t i = 0; i < r.size(); i++) {
      double w = threshold / std::max(threshold, norm(r[i]));
      for (int j = 0; j < 3; j++) {
        b[j] -= w * dot(jac[j][i], r[i]);
        for (int k = 0; k < 3; k++)
          h[j][k] += w * dot(jac[j][i], jac[k][i]);
      }
    }
    checkRank(h);
    if (h[0][0] + h[1][1] + h[2][2] < .05 * r.size())
      throw runtime_error("gyro scales too weakly observable");
    bool accepted = false;
    for (int trial = 0; trial < 10; trial++) {
      V dx = step(h, b, lambda), next = gains;
      for (int j = 0; j < 3; j++)
        next[j] = std::clamp(next[j] + dx[j], .65, 1.5);
      auto residual = integrate(log, data, bias, next);
      if (cost(residual) < cost(r)) {
        gains = next;
        r = std::move(residual);
        lambda = std::max(lambda / 4, 1.e-9);
        accepted = true;
        break;
      }
      lambda *= 10;
    }
    if (!accepted)
      break;
  }
  for (double k : gains)
    if (k <= .65001 || k >= 1.49999)
      throw runtime_error(
          "gyro scale at limit; check SI units and axis alignment");
  if (tiltRMSE(r) > 10.)
    throw runtime_error("poor training gravity agreement; check "
                        "synchronization, calibration and axes");
  return gains;
}
bool identical(const Log &a, const Log &b) {
  if (a.rows.size() != b.rows.size())
    return false;
  for (size_t i = 0; i < a.rows.size(); i++)
    if (a.rows[i].a != b.rows[i].a || a.rows[i].w != b.rows[i].w)
      return false;
  return true;
}
void report(const char *label, const Log &log, const Poses &data, V bias,
            V scale) {
  double raw = tiltRMSE(integrate(log, data, {}, identity));
  double centered = tiltRMSE(integrate(log, data, bias, identity));
  double corrected = tiltRMSE(integrate(log, data, bias, scale));
  std::cout << label << ',' << data.size() << ',' << raw << ',' << centered
            << ',' << corrected << '\n';
  if (corrected > centered)
    std::cerr << "warning: gain fit worsened " << label
              << " tilt relative to bias-only correction\n";
}
} // namespace
Profile selfCalibration(const Log &train, const Log &test) {
  if (identical(train, test))
    throw runtime_error("identical train and test observations");
  auto data = poses(train, true);
  auto bias = biasFromTrain(data);
  auto gains = fitGains(train, data, bias);
  Profile profile;
  profile.gyro.bias = bias;
  for (int j = 0; j < 3; j++)
    profile.gyro.scale[j][j] = gains[j];
  auto held = poses(test, false);
  std::cout
      << std::setprecision(12)
      << "split,rests,raw_rmse_deg,bias_only_rmse_deg,corrected_rmse_deg\n";
  report("train", train, data, bias, gains);
  report("test", test, held, bias, gains);
  return profile;
}
} // namespace imu
