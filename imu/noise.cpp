// Overlapping Allan deviation of stationary acceleration and angular rate logs.
#include "csv.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
constexpr const char *labels[] = {"ax", "ay", "az", "gx", "gy", "gz"};
using Axes = std::array<double, 6>;
struct Level {
  double tau;
  size_t count;
  Axes dev;
};

double norm(const Axes &a, size_t offset) {
  return std::hypot(a[offset], a[offset + 1], a[offset + 2]);
}

// Collect Welford statistics while parsing. Only six values per row
// are needed for the overlapping Allan calculation.
std::vector<Level> overlapping(const std::string &path, Axes &mean, Axes &sd) {
  double t0 = 0, last = 0, minDt = std::numeric_limits<double>::infinity(),
         maxDt = 0;
  double minTemp = std::numeric_limits<double>::infinity(), maxTemp = -minTemp;
  std::vector<Axes> sums;
  double gyroPeak = 0, accExcursion = 0;
  bool hasTemp = imu::readSamples(path, [&](const imu::Sample &x) {
    double t = x.time;
    if (sums.empty())
      t0 = t;
    else {
      const double dt = t - last;
      minDt = std::min(minDt, dt);
      maxDt = std::max(maxDt, dt);
    }
    last = t;
    minTemp = std::min(minTemp, x.temp);
    maxTemp = std::max(maxTemp, x.temp);
    sums.push_back({x.a[0], x.a[1], x.a[2], x.w[0], x.w[1], x.w[2]});
    gyroPeak = std::max(gyroPeak, imu::norm(x.w));
    auto &row = sums.back();
    for (size_t j = 0; j < 6; j++) {
      double delta = row[j] - mean[j];
      mean[j] += delta / sums.size();
      sd[j] += delta * (row[j] - mean[j]);
    }
  });
  const size_t n = sums.size();
  if (n < 64)
    throw std::runtime_error("need at least 64 stationary samples");
  const double dt = (last - t0) / double(n - 1);
  if (!(dt > 0) || !std::isfinite(dt) || minDt < 0.99 * dt || maxDt > 1.01 * dt)
    throw std::runtime_error(
        "expected regular sampling within 1% of the mean time step");
  std::cerr << "samples=" << n << " dt_s=" << dt;
  if (hasTemp) {
    std::cerr << " temperature_C=[" << minTemp << "," << maxTemp << "]";
    if (maxTemp - minTemp > 1)
      std::cerr << " (warning: changing temperature)";
  }
  std::cerr << "\n";
  for (double &v : sd)
    v = std::sqrt(v / (n - 1));
  // Subtract gravity before accumulating, then reuse sample storage for
  // inclusive prefix sums. A leading zero would double capacity at powers of
  // two.
  Axes total{};
  for (auto &x : sums) {
    for (size_t j = 0; j < 6; j++)
      x[j] -= mean[j];
    accExcursion = std::max(accExcursion, norm(x, 0));
    for (size_t j = 0; j < 6; j++)
      total[j] += x[j];
    x = total;
  }
  const double gravity = norm(mean, 0), gyroMean = norm(mean, 3);
  std::cerr << "acc_mean_norm=" << gravity
            << " acc_max_excursion=" << accExcursion
            << " gyro_mean_norm=" << gyroMean << " gyro_peak=" << gyroPeak
            << "\n";
  if (!(std::abs(gravity - 9.80665) <= 1 && accExcursion <= 1 &&
        gyroMean <= 0.05 && gyroPeak <= 0.15))
    throw std::runtime_error(
        "recording is not sufficiently stationary or uses unexpected units");

  std::vector<Level> levels;
  for (size_t m = 1; m <= n / 8; m *= 2) {
    Level level{m * dt, n - 2 * m + 1, {}};
    for (size_t i = 0; i < level.count; ++i) {
      for (size_t j = 0; j < 6; ++j) {
        const double d = sums[i + 2 * m - 1][j] - 2 * sums[i + m - 1][j] +
                         (i ? sums[i - 1][j] : 0);
        level.dev[j] += d * d;
      }
    }
    for (auto &s : level.dev)
      s = std::sqrt(s / (2.0 * level.count)) / m;
    levels.push_back(level);
  }
  return levels;
}

// Only report a white-noise coefficient when the first four scales fit a -1/2
// slope.
std::string summarize(const std::vector<Level> &levels, const Axes &mean,
                      const Axes &sd) {
  std::ostringstream out;
  out << std::setprecision(15)
      << "axis,mean,stddev,min_adev,tau_at_min_s,short_slope,white_walk\n";
  for (size_t j = 0; j < 6; ++j) {
    const auto &best = *std::min_element(
        levels.begin(), levels.end(),
        [j](const Level &a, const Level &b) { return a.dev[j] < b.dev[j]; });
    out << labels[j] << ',' << mean[j] << ',' << sd[j] << ',' << best.dev[j]
        << ',' << best.tau << ',';
    double slope = 0, logWalk = 0;
    bool valid = true;
    for (int i = 0; i < 4; i++) {
      const auto &l = levels[i];
      if (!(l.dev[j] > 0)) {
        valid = false;
        break;
      }
      slope += (i - 1.5) * std::log2(l.dev[j]) / 5.0;
      logWalk += (std::log(l.dev[j]) + 0.5 * std::log(l.tau)) / 4;
    }
    if (valid)
      out << slope;
    out << ',';
    if (valid && std::abs(slope + 0.5) <= 0.10)
      out << std::exp(logWalk);
    out << "\n";
  }
  return out.str();
}
} // namespace

int main(int argc, char **argv) try {
  if (!(argc == 2 || (argc == 4 && std::string(argv[2]) == "--stats")))
    throw std::runtime_error("usage: imu_noise static.csv [--stats stats.csv]");
  Axes mean{}, sd{};
  const auto levels = overlapping(argv[1], mean, sd);
  const auto stats = summarize(levels, mean, sd);
  std::cerr << stats;
  if (argc == 4) {
    if (std::filesystem::exists(argv[3]) &&
        std::filesystem::equivalent(argv[1], argv[3]))
      throw std::runtime_error("stats output must differ from input");
    auto file = imu::output(argv[3]);
    file << stats;
    file.close();
  }
  std::cout << std::setprecision(15) << "tau_s,windows,ax,ay,az,gx,gy,gz\n";
  for (auto &level : levels) {
    std::cout << level.tau << ',' << level.count;
    for (auto s : level.dev)
      std::cout << ',' << s;
    std::cout << "\n";
  }
  return 0;
} catch (const std::exception &e) {
  std::cerr << "imu_noise: " << e.what() << '\n';
  return 1;
}
