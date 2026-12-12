// Overlapping Allan deviation of stationary acceleration and angular rate logs.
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
constexpr const char *header = "time,ax,ay,az,gx,gy,gz";
constexpr const char *labels[] = {"ax", "ay", "az", "gx", "gy", "gz"};
using Axes = std::array<double, 6>;
struct Samples {
  std::vector<Axes> rows;
  double dt;
};
struct Level {
  double tau;
  size_t count;
  Axes dev;
};

double norm(const Axes &a, size_t offset) {
  return std::hypot(a[offset], a[offset + 1], a[offset + 2]);
}

Samples readLog(const std::string &path) {
  std::ifstream stream(path);
  std::string line;
  if (!std::getline(stream, line))
    throw std::runtime_error("cannot read " + path);
  if (!line.empty() && line.back() == '\r')
    line.pop_back();
  const bool hasTemp = line == std::string(header) + ",temperature";
  if (line != header && !hasTemp)
    throw std::runtime_error("expected " + std::string(header) +
                             "[,temperature]");
  double t0 = 0, last = 0, minDt = std::numeric_limits<double>::infinity(),
         maxDt = 0;
  double minTemp = std::numeric_limits<double>::infinity(), maxTemp = -minTemp;
  Samples log;
  while (std::getline(stream, line)) {
    std::istringstream row(line);
    auto bad = std::runtime_error("invalid CSV at line " +
                                  std::to_string(log.rows.size() + 2));
    auto number = [&](bool first = false) {
      char sep;
      double x;
      if (!first && (!(row >> sep) || sep != ','))
        throw bad;
      if (!(row >> x) || !std::isfinite(x))
        throw bad;
      return x;
    };
    const double t = number(true);
    if (log.rows.empty())
      t0 = t;
    else {
      const double dt = t - last;
      if (!(dt > 0))
        throw std::runtime_error("timestamps must increase");
      minDt = std::min(minDt, dt);
      maxDt = std::max(maxDt, dt);
    }
    last = t;
    Axes sample;
    for (auto &x : sample)
      x = number();
    if (hasTemp) {
      const double temp = number();
      minTemp = std::min(minTemp, temp);
      maxTemp = std::max(maxTemp, temp);
    }
    char extra;
    if (row >> extra)
      throw bad;
    log.rows.push_back(sample);
  }
  if (stream.bad())
    throw std::runtime_error("I/O error reading " + path);
  const size_t n = log.rows.size();
  if (n < 64)
    throw std::runtime_error("need at least 64 stationary samples");
  log.dt = (last - t0) / double(n - 1);
  if (!(log.dt > 0) || !std::isfinite(log.dt) || minDt < 0.99 * log.dt ||
      maxDt > 1.01 * log.dt)
    throw std::runtime_error(
        "expected regular sampling within 1% of the mean time step");
  std::cerr << "samples=" << n << " dt_s=" << log.dt;
  if (hasTemp) {
    std::cerr << " temperature_C=[" << minTemp << "," << maxTemp << "]";
    if (maxTemp - minTemp > 1)
      std::cerr << " (warning: changing temperature)";
  }
  std::cerr << "\n";
  return log;
}

// Subtract a constant per channel before summing to avoid cancellation from
// gravity.
void centerAndCheck(Samples &log, Axes &mean, Axes &sd) {
  size_t n = 0;
  double gyroPeak = 0, accExcursion = 0;
  for (auto &x : log.rows) {
    ++n;
    gyroPeak = std::max(gyroPeak, norm(x, 3));
    for (size_t j = 0; j < 6; ++j) {
      const double delta = x[j] - mean[j];
      mean[j] += delta / n;
      sd[j] += delta * (x[j] - mean[j]);
    }
  }
  for (double &s : sd)
    s = std::sqrt(s / (n - 1));
  for (auto &x : log.rows) {
    for (size_t j = 0; j < 6; ++j)
      x[j] -= mean[j];
    accExcursion = std::max(accExcursion, norm(x, 0));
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
}

std::vector<Level> overlapping(Samples &log) {
  // In-place inclusive prefixes. Each m contributes every adjacent pair of
  // m-sample means.
  auto &sums = log.rows;
  const size_t n = sums.size();
  for (size_t i = 1; i < n; ++i)
    for (size_t j = 0; j < 6; ++j)
      sums[i][j] += sums[i - 1][j];
  std::vector<Level> levels;
  for (size_t m = 1; m <= n / 8; m *= 2) {
    Level level{m * log.dt, n - 2 * m + 1, {}};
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
  auto log = readLog(argv[1]);
  Axes mean{}, sd{};
  centerAndCheck(log, mean, sd);
  const auto levels = overlapping(log);
  const auto stats = summarize(levels, mean, sd);
  std::cerr << stats;
  if (argc == 4) {
    if (std::filesystem::exists(argv[3]) &&
        std::filesystem::equivalent(argv[1], argv[3]))
      throw std::runtime_error("stats output must differ from input");
    std::ofstream file(argv[3]);
    file.exceptions(std::ios::badbit | std::ios::failbit);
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
