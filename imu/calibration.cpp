#include "imu.hpp"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <numeric>
#include <stdexcept>
namespace imu {
using namespace std;
double norm(const V &v) { return hypot(v[0], v[1], v[2]); }
namespace {
using Vec = vector<double>;
using Matrix = vector<Vec>;
using Response = vector<V>;
V product(const M &m, const V &v) {
  V result{};
  for (int i = 0; i < 3; i++)
    result[i] = inner_product(m[i].begin(), m[i].end(), v.begin(), 0.);
  return result;
}
M inverse(M a) {
  for (auto &row : a)
    if (!isfinite(norm(row)) || norm(row) > 10)
      throw runtime_error("invalid IMU scale, check SI units and axis labels");
  M inv = Instrument{}.scale;
  for (int i = 0; i < 3; i++) {
    int pivot = i;
    for (int j = i + 1; j < 3; j++)
      if (abs(a[j][i]) > abs(a[pivot][i]))
        pivot = j;
    swap(a[pivot], a[i]);
    swap(inv[pivot], inv[i]);
    double d = a[i][i];
    if (!isfinite(d) || abs(d) < 1e-8)
      throw runtime_error("singular IMU scale matrix");
    for (int k = 0; k < 3; k++) {
      a[i][k] /= d;
      inv[i][k] /= d;
    }
    for (int j = 0; j < 3; j++)
      if (i != j) {
        double factor = a[j][i];
        for (int k = 0; k < 3; k++) {
          a[j][k] -= factor * a[i][k];
          inv[j][k] -= factor * inv[i][k];
        }
      }
  }
  for (auto &row : inv)
    if (!isfinite(norm(row)) || norm(row) > 10)
      throw runtime_error(
          "invalid IMU scale, check units and orientation labels");
  return inv;
}

// Givens QR with three right-hand sides. IRLS weights are shared across
// a segment's three axes to reduce the influence of a mislabeled interval.
Response regression(const Matrix &x, const Response &y, double threshold) {
  size_t n = x[0].size();
  if (x.size() < n)
    throw runtime_error("too few independent references");
  Vec weights(x.size(), 1), scale(n);
  for (auto &row : x)
    for (size_t j = 0; j < n; j++)
      scale[j] = max(scale[j], abs(row[j]));
  for (double s : scale)
    if (s < 1e-10)
      throw runtime_error("unexcited axis or missing temperature variation");
  Response coefficients(n);
  for (int iter = 0; iter < 15; iter++) {
    Matrix upper(n, Vec(n + 3));
    for (size_t i = 0; i < x.size(); i++) {
      Vec row(n + 3);
      for (size_t j = 0; j < n; j++)
        row[j] = weights[i] * x[i][j] / scale[j];
      for (int k = 0; k < 3; k++)
        row[n + k] = weights[i] * y[i][k];
      for (size_t j = 0; j < n; j++) {
        double d = hypot(upper[j][j], row[j]);
        if (!d)
          continue;
        double c = upper[j][j] / d, s = row[j] / d;
        for (size_t k = j; k < n + 3; k++) {
          double u = upper[j][k];
          upper[j][k] = c * u + s * row[k];
          row[k] = -s * u + c * row[k];
        }
      }
    }
    for (size_t i = n; i-- > 0;) {
      if (upper[i][i] < 1e-5 * sqrt(double(x.size())))
        throw runtime_error("rank deficient IMU references");
      for (int k = 0; k < 3; k++) {
        double b = upper[i][n + k];
        for (size_t j = i + 1; j < n; j++)
          b -= upper[i][j] * coefficients[j][k] * scale[j];
        coefficients[i][k] = b / (upper[i][i] * scale[i]);
      }
    }
    double change = 0;
    for (size_t i = 0; i < x.size(); i++) {
      V r = y[i];
      for (size_t j = 0; j < n; j++)
        for (int k = 0; k < 3; k++)
          r[k] -= x[i][j] * coefficients[j][k];
      double w = sqrt(threshold / max(threshold, norm(r)));
      change = max(change, abs(w - weights[i]));
      weights[i] = w;
    }
    if (change < 1e-7)
      break;
  }
  return coefficients;
}
void unpack(const Response &coeff, Instrument &s, bool thermal) {
  s.bias = coeff[0];
  for (int k = 0; k < 3; k++)
    for (int j = 0; j < 3; j++)
      s.scale[k][j] = coeff[1 + j][k];
  if (thermal)
    s.slope = coeff[4];
  inverse(s.scale);
}
V corrected(const Instrument &s, const M &inv, V x, double delta) {
  for (int k = 0; k < 3; k++)
    x[k] -= s.bias[k] + s.slope[k] * delta;
  return product(inv, x);
}
} // namespace
// Pose targets are specific force in SI units by this point.
Profile fit(const vector<Segment> &refs, bool thermal, bool gSensitivity,
            bool staticOnly) {
  Profile p;
  Matrix x;
  Response y;
  p.thermal = thermal;
  if (thermal) {
    p.low = numeric_limits<double>::infinity();
    p.high = -p.low;
    for (auto &s : refs)
      if (s.kind == "pose") {
        p.low = min(p.low, s.mean.temp);
        p.high = max(p.high, s.mean.temp);
      }
    if (p.high - p.low < 3 - 1e-8)
      throw runtime_error("need >=3 deg C static temperature span");
    p.reference = (p.low + p.high) / 2;
  }
  for (auto &s : refs)
    if (s.kind == "pose") {
      x.push_back({1, s.target[0], s.target[1], s.target[2]});
      if (thermal)
        x.back().push_back(s.mean.temp - p.reference);
      y.push_back(s.mean.a);
    }
  if (x.size() < 6)
    throw runtime_error("need at least six static poses");
  unpack(regression(x, y, .025), p.acc, thermal);
  auto inv = inverse(p.acc.scale);
  x.clear();
  y.clear();
  for (auto &s : refs) {
    if (staticOnly && s.kind != "pose")
      throw runtime_error("--static-only requires pose labels only");
    V rate = s.kind == "pose" ? V{} : s.target;
    if (s.kind == "turn")
      for (auto &w : rate)
        w /= s.mean.time;
    x.push_back({1});
    if (!staticOnly)
      x.back().insert(x.back().end(), rate.begin(), rate.end());
    double dt = s.mean.temp - p.reference;
    if (thermal)
      x.back().push_back(dt);
    if (gSensitivity) {
      auto a = corrected(p.acc, inv, s.mean.a, dt);
      x.back().insert(x.back().end(), a.begin(), a.end());
    }
    y.push_back(s.mean.w);
  }
  auto coeff = regression(x, y, .001);
  if (staticOnly) {
    p.gyro.bias = coeff[0];
    if (thermal)
      p.gyro.slope = coeff[1];
  } else {
    unpack(coeff, p.gyro, thermal);
  }
  if (gSensitivity)
    for (int j = 0; j < 3; j++)
      for (int k = 0; k < 3; k++)
        p.coupling[k][j] = coeff[(staticOnly ? 1 : 4) + thermal + j][k];
  return p;
}
Profile biasOnly(const Log &log) {
  auto &data = log.rows;
  if (data.size() < 50 || data.back().time - data.front().time < 1)
    throw runtime_error("need >=50 static samples spanning >=1 s");
  Profile p;
  V acc{};
  for (auto &x : data)
    for (int j = 0; j < 3; j++) {
      acc[j] += x.a[j] / data.size();
      p.gyro.bias[j] += x.w[j] / data.size();
    }
  double sa = 0, sw = 0;
  for (auto &x : data)
    for (int j = 0; j < 3; j++) {
      sa += pow(x.a[j] - acc[j], 2);
      sw += pow(x.w[j] - p.gyro.bias[j], 2);
    }
  if (abs(norm(acc) - 9.81) > 2 || norm(p.gyro.bias) > .2 ||
      sqrt(sa / data.size()) > .5 || sqrt(sw / data.size()) > .05)
    throw runtime_error("motion or wrong units in static recording");
  return p;
}
void apply(const Profile &p, Log &log) {
  if (p.thermal && !log.temperature)
    throw runtime_error("temperature column required");
  auto aInv = inverse(p.acc.scale), wInv = inverse(p.gyro.scale);
  size_t outside = 0;
  for (auto &x : log.rows) {
    double dt = p.thermal ? x.temp - p.reference : 0;
    if (p.thermal && (x.temp < p.low - 1e-8 || x.temp > p.high + 1e-8))
      outside++;
    x.a = corrected(p.acc, aInv, x.a, dt);
    auto cross = product(p.coupling, x.a);
    for (int j = 0; j < 3; j++)
      x.w[j] -= cross[j];
    x.w = corrected(p.gyro, wInv, x.w, dt);
    if (!isfinite(norm(x.a)) || !isfinite(norm(x.w)))
      throw runtime_error("nonfinite corrected sample");
  }
  if (outside)
    cerr << "warning: extrapolating temperature for " << outside
         << " samples\n";
}
void evaluate(const vector<Segment> &before, const vector<Segment> &after) {
  struct Metric {
    double raw = 0, cal = 0;
    int n = 0;
    void add(V a, V b, V target, double factor = 1) {
      for (int j = 0; j < 3; j++) {
        raw += pow(factor * a[j] - target[j], 2);
        cal += pow(factor * b[j] - target[j], 2);
      }
      n++;
    }
    void print(string name) const {
      if (n)
        cout << name << ',' << n << ',' << sqrt(raw / n) << ',' << sqrt(cal / n)
             << '\n';
    }
  } acc, zero, turn, rate;
  for (size_t i = 0; i < before.size(); i++) {
    auto &s = before[i];
    auto &a = s.mean;
    auto &b = after[i].mean;
    if (s.kind == "pose") {
      acc.add(a.a, b.a, s.target);
      zero.add(a.w, b.w, V{});
    } else if (s.kind == "turn")
      turn.add(a.w, b.w, s.target, a.time);
    else
      rate.add(a.w, b.w, s.target);
  }
  cout << "metric,segments,raw_vector_rmse,corrected_vector_rmse\n";
  acc.print("specific_force_m_s2");
  zero.print("static_gyro_rad_s");
  turn.print("turn_rad");
  rate.print("rate_rad_s");
}
} // namespace imu
