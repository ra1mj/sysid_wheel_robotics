#pragma once
#include "../common/qr.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <numeric>
#include <stdexcept>
#include <vector>
namespace regression {
using namespace std;
template <int N> using Row = array<double, N + 1>;
template <int N> struct Fit {
  Row<N> beta{};
  double condition;
};

// Compare the triangular factor after normalizing predictor units.
template <int N> Fit<N> finish(const lsq::QR<N> &qr) {
  int n = qr.n;
  using Row = regression::Row<N>;
  auto &r = qr.r;
  constexpr auto singular =
      "insufficient excitation: vary speed, direction, acceleration and pose";
  Row scale{}, sums{}, inverse_sums{}, rhs{};
  for (int j = 0; j < n; ++j) {
    scale[j] = qr.columnNorm(j);
    if (!isfinite(scale[j]) || !(r[j][j] > 1e-10 * scale[j]))
      throw runtime_error(singular);
    rhs[j] = r[j][N];
  }
  for (int j = 0; j < n; ++j) {
    Row e{};
    e[j] = 1;
    auto column = qr.backsolve(e);
    for (int i = 0; i < n; ++i) {
      sums[i] += abs(r[i][j]) / scale[j];
      inverse_sums[i] += abs(column[i]) * scale[i];
    }
  }
  double condition = *max_element(sums.begin(), sums.end()) *
                     *max_element(inverse_sums.begin(), inverse_sums.end());
  if (!isfinite(condition) || condition > 1e8)
    throw runtime_error(singular);
  return {qr.backsolve(rhs), condition};
}

template <int N> double error(const Row<N> &x, const Row<N> &b) {
  double residual = inner_product(x.begin(), x.begin() + N, b.begin(), -x[N]);
  if (!isfinite(residual))
    throw runtime_error("non-finite residual; check units and data");
  return residual;
}

inline double median(vector<double> x) {
  auto middle = x.begin() + x.size() / 2;
  nth_element(x.begin(), middle, x.end());
  return x.size() % 2 ? *middle
                      : .5 * (*middle + *max_element(x.begin(), middle));
}

template <int N>
Fit<N> estimate(const vector<Row<N>> &rows, int n, double forget, bool robust) {
  if (n < 1 || n > N || rows.empty())
    throw runtime_error("invalid regression dimension");
  lsq::QR<N> qr(n);
  for (const auto &row : rows)
    qr.add(row, 1., sqrt(forget));
  Fit<N> fit = finish(qr);
  if (!robust)
    return fit;

  vector<double> residuals;
  residuals.reserve(rows.size());
  for (int iter = 0; iter < 50; ++iter) {
    residuals.clear();
    for (const auto &row : rows)
      residuals.push_back(error<N>(row, fit.beta));
    double center = median(residuals);
    for (double &v : residuals)
      v = abs(v - center);
    double cutoff = max(1e-12, 1.345 * 1.4826 * median(residuals));
    lsq::QR<N> weighted(n);
    for (const auto &row : rows) {
      double magnitude = abs(error<N>(row, fit.beta));
      weighted.add(row, magnitude <= cutoff ? 1. : sqrt(cutoff / magnitude));
    }
    auto next = finish(weighted);
    bool done = true;
    for (int j = 0; j < n; ++j)
      if (abs(fit.beta[j] - next.beta[j]) > 1e-10 * (1. + abs(next.beta[j])))
        done = false;
    fit = next;
    if (done)
      return fit;
  }
  cerr << "warning: Huber IRLS reached iteration limit\n";
  return fit;
}

} // namespace regression
