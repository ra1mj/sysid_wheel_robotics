// Static accelerometer calibration using gravity magnitude, without pose
// labels.
#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
using std::runtime_error;
using std::string;
using V = std::array<double, 3>;
// Bias in g, followed by the six independent entries of a symmetric map.
using P = std::array<double, 9>;
using H = std::array<P, 9>;
const string sample_header = "time,ax,ay,az,gx,gy,gz";
const string calibration_header = "gravity,bx,by,bz,cxx,cyy,czz,cxy,cxz,cyz";
struct Log {
  string header;
  std::vector<std::vector<double>> rows;
};
double scalar(const string &text) {
  std::istringstream in(text);
  double x;
  string extra;
  if (!(in >> x) || in >> extra || !std::isfinite(x))
    throw runtime_error("expected finite number");
  return x;
}
Log read(const string &path, bool params = false) {
  std::ifstream in(path);
  Log log;
  if (!std::getline(in, log.header))
    throw runtime_error("unreadable CSV " + path);
  if (!log.header.empty() && log.header.back() == '\r')
    log.header.pop_back();
  const bool temp = log.header == sample_header + ",temperature";
  if (params ? log.header != calibration_header
             : !temp && log.header != sample_header)
    throw runtime_error("unexpected CSV header: " + path);
  const int count = params ? 10 : (temp ? 8 : 7);
  for (string line; std::getline(in, line);) {
    try {
      std::vector<double> row(count);
      std::istringstream inrow(line);
      for (double &x : row) {
        string text;
        if (!std::getline(inrow, text, ','))
          throw runtime_error("missing column");
        x = scalar(text);
      }
      if (!inrow.eof())
        throw runtime_error("extra column");
      if (!params && !log.rows.empty() && row[0] <= log.rows.back()[0])
        throw runtime_error("timestamps must increase");
      log.rows.push_back(std::move(row));
    } catch (const runtime_error &e) {
      throw runtime_error(path + ":" + std::to_string(log.rows.size() + 2) +
                          ": " + e.what());
    }
  }
  if (in.bad() || log.rows.empty() || (params && log.rows.size() != 1))
    throw runtime_error("invalid row count: " + path);
  return log;
}
double norm(V v) { return std::hypot(v[0], v[1], v[2]); }
double gravity(double g) {
  if (g < 1. || g > 30.)
    throw runtime_error("gravity must be in [1,30] m/s^2");
  return g;
}

V map(const P &p, V v) {
  return {p[3] * v[0] + p[6] * v[1] + p[7] * v[2],
          p[6] * v[0] + p[4] * v[1] + p[8] * v[2],
          p[7] * v[0] + p[8] * v[1] + p[5] * v[2]};
}
V center(const P &p, V x) { return {x[0] - p[0], x[1] - p[1], x[2] - p[2]}; }
V correct(const P &p, V x) { return map(p, center(p, x)); }
bool spd(double a, double b, double c, double d, double e, double f) {
  return a > 0 && a * b > d * d &&
         a * b * c + 2 * d * e * f - a * f * f - b * e * e - c * d * d > 0;
}
bool admissible(const P &p) {
  // Sylvester's criterion on C - .25I and 4I - C bounds all eigenvalues.
  return norm({p[0], p[1], p[2]}) < .5 &&
         spd(p[3] - .25, p[4] - .25, p[5] - .25, p[6], p[7], p[8]) &&
         spd(4 - p[3], 4 - p[4], 4 - p[5], -p[6], -p[7], -p[8]);
}

using Samples = std::vector<V>;
Samples static_means(const Log &log, double g) {
  Samples result;
  for (const auto &row : log.rows) {
    V x{row[1] / g, row[2] / g, row[3] / g};
    if (norm(x) < .25 || norm(x) > 2 || norm({row[4], row[5], row[6]}) > .15)
      throw runtime_error(
          "expected static means in SI units, check sample at t=" +
          std::to_string(row[0]));
    result.push_back(x);
  }
  return result;
}

double median(std::vector<double> v) {
  auto mid = v.begin() + v.size() / 2;
  std::nth_element(v.begin(), mid, v.end());
  return *mid;
}
double scale(const Samples &x, const P &p) {
  std::vector<double> errors;
  for (auto v : x)
    errors.push_back(std::abs(norm(correct(p, v)) - 1));
  return std::clamp(2.5 * median(errors), .00025, .15);
}
double loss(const Samples &x, const P &p, double sigma) {
  double sum = 0;
  for (auto v : x) {
    double r = (norm(correct(p, v)) - 1) / sigma;
    sum += std::log1p(r * r);
  }
  return sum;
}

// Undamped Cholesky pivots expose geometrically unobservable parameters.
P solve(H a, P b) {
  double largest = 0;
  for (int j = 0; j < 9; j++)
    largest = std::max(largest, a[j][j]);
  for (int j = 0; j < 9; j++) {
    for (int k = 0; k <= j; k++) {
      for (int i = 0; i < k; i++)
        a[j][k] -= a[j][i] * a[k][i];
      if (j == k) {
        if (a[j][j] <= largest * 1e-6)
          throw runtime_error("rank deficient: use diverse diagonal poses, not "
                              "just the six faces");
        a[j][j] = std::sqrt(a[j][j]);
      } else
        a[j][k] /= a[k][k];
    }
    for (int i = 0; i < j; i++)
      b[j] -= a[j][i] * b[i];
    b[j] /= a[j][j];
  }
  for (int j = 8; j >= 0; j--) {
    for (int i = j + 1; i < 9; i++)
      b[j] -= a[i][j] * b[i];
    b[j] /= a[j][j];
  }
  return b;
}
P increment(const Samples &data, const P &p, double sigma) {
  H a{};
  P b{};
  for (auto x : data) {
    auto y = center(p, x), u = map(p, y);
    const double length = norm(u);
    if (length < 1e-10)
      continue;
    const double r = length - 1, w = 1 / (1 + (r / sigma) * (r / sigma));
    for (double &v : u)
      v /= length;
    // Analytic Jacobian of ||C(x-b)||-1. Off-diagonal entries occur twice.
    auto v = map(p, u);
    P j{-v[0],
        -v[1],
        -v[2],
        u[0] * y[0],
        u[1] * y[1],
        u[2] * y[2],
        u[0] * y[1] + u[1] * y[0],
        u[0] * y[2] + u[2] * y[0],
        u[1] * y[2] + u[2] * y[1]};
    for (int k = 0; k < 9; k++) {
      b[k] -= w * r * j[k];
      for (int i = 0; i <= k; i++)
        a[k][i] += w * j[i] * j[k];
    }
  }
  return solve(a, b);
}
void quality(const Samples &data, const P &p) {
  V lo{}, hi{};
  Samples inliers, directions;
  for (auto x : data) {
    auto u = correct(p, x);
    double d = norm(u);
    if (std::abs(d - 1) > .03)
      continue;
    inliers.push_back(x);
    for (int j = 0; j < 3; j++) {
      u[j] /= d;
      lo[j] = std::min(lo[j], u[j]);
      hi[j] = std::max(hi[j], u[j]);
    }
    if (directions.size() < 12 &&
        std::none_of(directions.begin(), directions.end(), [&](V v) {
          return norm({v[0] - u[0], v[1] - u[1], v[2] - u[2]}) < .087;
        }))
      directions.push_back(u);
  }
  if (inliers.size() < .8 * data.size() || directions.size() < 12)
    throw runtime_error("need >=12 distinct static orientations and >=80% "
                        "within 3% of gravity");
  for (int j = 0; j < 3; j++)
    if (lo[j] > -.3 || hi[j] < .3)
      throw runtime_error(
          "orientation coverage must include both signs on each axis");
  // Recheck numerical rank without letting gross errors fill missing
  // directions.
  increment(inliers, p, 1.);
}
P fit(const Samples &data) {
  if (data.size() < 12)
    throw runtime_error("need >=12 static means");
  P p{0, 0, 0, 1, 1, 1, 0, 0, 0};
  for (int iter = 0; iter < 50; iter++) {
    double s = scale(data, p), previous = loss(data, p, s);
    P step = increment(data, p, s);
    bool improved = false;
    for (double alpha = 1; alpha > 1e-7; alpha *= .5) {
      auto trial = p;
      for (int j = 0; j < 9; j++)
        trial[j] += alpha * step[j];
      if (admissible(trial) && loss(data, trial, s) < previous) {
        p = trial;
        improved = true;
        break;
      }
    }
    if (!improved)
      break;
  }
  quality(data, p);
  return p;
}
void report(const string &label, const Samples &data, const P &p, double g) {
  double before = 0, after = 0;
  std::vector<double> errors;
  for (auto x : data) {
    double a = (norm(x) - 1) * g, b = (norm(correct(p, x)) - 1) * g;
    before += a * a;
    after += b * b;
    errors.push_back(std::abs(b));
  }
  std::cout << label << ',' << data.size() << ','
            << std::sqrt(before / data.size()) << ','
            << std::sqrt(after / data.size()) << ',' << median(errors) << '\n';
}
void save(const string &path, const P &p, double g) {
  std::ofstream f(path);
  f.exceptions(std::ios::failbit | std::ios::badbit);
  f << std::setprecision(17) << calibration_header << '\n' << g;
  for (int i = 0; i < 9; i++)
    f << ',' << p[i] * (i < 3 ? g : 1.);
  f << '\n';
  f.close();
}
void apply_calibration(const Log &params, const Log &input,
                       const string &path) {
  const auto &row = params.rows.front();
  double g = gravity(row[0]);
  P p{};
  for (int i = 0; i < 9; i++)
    p[i] = row[i + 1] / (i < 3 ? g : 1.);
  if (!admissible(p))
    throw runtime_error(
        "invalid bias or non-positive/ill-conditioned correction");
  std::ofstream f(path);
  f.exceptions(std::ios::failbit | std::ios::badbit);
  f << std::setprecision(17) << input.header << '\n';
  for (auto &r : input.rows) {
    auto x = correct(p, {r[1] / g, r[2] / g, r[3] / g});
    if (!std::isfinite(norm(x) * g))
      throw runtime_error("non-finite corrected acceleration");
    f << r[0];
    for (double v : x)
      f << ',' << g * v;
    for (size_t j = 4; j < r.size(); j++)
      f << ',' << r[j];
    f << '\n';
  }
  f.close();
}
} // namespace

int main(int argc, char **argv) try {
  if (argc >= 5 && std::filesystem::exists(argv[4]) &&
      (std::filesystem::equivalent(argv[2], argv[4]) ||
       std::filesystem::equivalent(argv[3], argv[4])))
    throw runtime_error("output would overwrite input");
  if ((argc == 5 || argc == 6) && string(argv[1]) == "fit") {
    double g = argc == 6 ? gravity(scalar(argv[5])) : 9.80665;
    auto train = static_means(read(argv[2]), g),
         test = static_means(read(argv[3]), g);
    if (std::filesystem::equivalent(argv[2], argv[3]))
      throw runtime_error("provide separate train and test files");
    auto p = fit(train);
    save(argv[4], p, g);
    std::cout << std::setprecision(12)
              << "split,count,raw_norm_rmse_m_s2,corrected_norm_rmse_m_s2,"
                 "corrected_median_abs_m_s2\n";
    report("train", train, p, g);
    report("test", test, p, g);
  } else if (argc == 5 && string(argv[1]) == "apply") {
    apply_calibration(read(argv[2], true), read(argv[3]), argv[4]);
  } else
    throw runtime_error("usage: imu_ellipsoid fit train.csv test.csv "
                        "calibration.csv [gravity_m_s2]\n       imu_ellipsoid "
                        "apply calibration.csv input.csv output.csv");
  return 0;
} catch (const std::exception &e) {
  std::cerr << e.what() << '\n';
  return 1;
}
