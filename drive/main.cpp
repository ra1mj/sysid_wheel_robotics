// Calibrate wheel geometry using independent planar poses and encoder angles.
#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
using Wheels = std::array<double, 4>;
using Vec = std::vector<double>;
using std::runtime_error;
constexpr double tau = 6.2831853071795864769;
struct Layout {
  int n;
  // Dot products with wheel distances give body dx, dy, span * dtheta.
  Wheels x, y, turn;
  std::string header;
};
Layout layout(const std::string &name) {
  if (name == "diff")
    return {2, {.5, .5}, {}, {-1, 1}, "left_m,right_m,track_m"};
  if (name == "mecanum")
    return {4,
            {.25, .25, .25, .25},
            {-.25, .25, .25, -.25},
            {-.25, .25, -.25, .25},
            "fl_m,fr_m,rl_m,rr_m,lever_m"};
  if (name == "omni3") {
    const double h = std::sqrt(3.) / 3;
    return {3,
            {0, -h, h},
            {2. / 3, -1. / 3, -1. / 3},
            {1. / 3, 1. / 3, 1. / 3},
            "front_m,rear_left_m,rear_right_m,base_radius_m"};
  }
  throw runtime_error("unknown drive layout");
}

struct Pose {
  double x, y, a;
};
struct Sample {
  double time;
  Pose pose;
  Wheels phi{};
};
using Log = std::vector<Sample>;
double number(const std::string &s) {
  std::istringstream in(s);
  double x;
  std::string extra;
  if (!(in >> x) || in >> extra || !std::isfinite(x))
    throw runtime_error("expected a finite number");
  return x;
}
Log load(const char *path, int n) {
  std::ifstream in(path);
  if (!in)
    throw runtime_error(std::string("cannot open ") + path);
  Log rows;
  for (std::string line; std::getline(in, line);) {
    try {
      std::istringstream fields(line);
      auto next = [&]() {
        std::string s;
        if (!std::getline(fields, s, ','))
          throw runtime_error("missing column");
        return number(s);
      };
      Sample r{next(), {next(), next(), next()}};
      for (int j = 0; j < n; j++)
        r.phi[j] = next();
      if (!fields.eof())
        throw runtime_error("extra column");
      if (!rows.empty() && r.time <= rows.back().time)
        throw runtime_error("timestamps must increase");
      rows.push_back(r);
    } catch (const runtime_error &e) {
      throw runtime_error(std::string(path) + ":" +
                          std::to_string(rows.size() + 1) + ": " + e.what());
    }
  }
  if (in.bad() || rows.size() < 2)
    throw runtime_error(std::string("incomplete log: ") + path);
  return rows;
}

double wrap(double a) { return std::remainder(a, tau); }
double sinc(double a) { return std::abs(a) < 1e-8 ? 1. : std::sin(a) / a; }
// SE(2) log and exponential under constant body twist per sample interval.
Pose delta(Pose p, Pose q) {
  const double a = wrap(q.a - p.a), mid = p.a + a / 2, dx = q.x - p.x,
               dy = q.y - p.y;
  return {(dx * std::cos(mid) + dy * std::sin(mid)) / sinc(a / 2),
          (-dx * std::sin(mid) + dy * std::cos(mid)) / sinc(a / 2), a};
}
Pose advance(Pose p, Pose u) {
  const double mid = p.a + u.a / 2, k = sinc(u.a / 2);
  return {p.x + k * (std::cos(mid) * u.x - std::sin(mid) * u.y),
          p.y + k * (std::sin(mid) * u.x + std::cos(mid) * u.y),
          wrap(p.a + u.a)};
}

struct Row {
  Wheels a;
  double b;
};
using System = std::vector<Row>;
double dot(const Wheels &a, const Wheels &b) {
  return std::inner_product(a.begin(), a.end(), b.begin(), 0.);
}
Wheels coeff(const Log &log, size_t i, Wheels c) {
  for (size_t j = 0; j < c.size(); j++)
    c[j] *= log[i].phi[j] - log[i - 1].phi[j];
  return c;
}

// Householder QR with column pivoting. At most four parameters per stage.
Wheels solve(System rows, const Vec &weights, int n) {
  std::array<int, 4> order{0, 1, 2, 3};
  for (size_t i = 0; i < rows.size(); i++) {
    const double w = std::sqrt(weights[i]);
    for (double &x : rows[i].a)
      x *= w;
    rows[i].b *= w;
  }
  double first_norm = 0;
  for (int k = 0; k < n; k++) {
    int pivot = k;
    double norm = 0;
    for (int j = k; j < n; j++) {
      double sq = 0;
      for (size_t i = k; i < rows.size(); i++)
        sq += rows[i].a[j] * rows[i].a[j];
      if (sq > norm * norm) {
        pivot = j;
        norm = std::sqrt(sq);
      }
    }
    if (k == 0)
      first_norm = norm;
    if (!std::isfinite(norm) || norm <= first_norm * 1e-4)
      throw runtime_error("insufficient independent wheel motion; vary "
                          "translation and rotation");
    std::swap(order[k], order[pivot]);
    for (auto &r : rows)
      std::swap(r.a[k], r.a[pivot]);

    const double diag = -std::copysign(norm, rows[k].a[k]);
    rows[k].a[k] -= diag;
    const double factor = -1. / (diag * rows[k].a[k]);
    // Store the reflection vector temporarily in the current column.
    for (int j = k + 1; j <= n; j++) {
      auto value = [&](size_t i) -> double & {
        return j == n ? rows[i].b : rows[i].a[j];
      };
      double s = 0;
      for (size_t i = k; i < rows.size(); i++)
        s += rows[i].a[k] * value(i);
      for (size_t i = k; i < rows.size(); i++)
        value(i) -= factor * s * rows[i].a[k];
    }
    rows[k].a[k] = diag;
  }
  Wheels result{};
  for (int k = n - 1; k >= 0; k--) {
    double rhs = rows[k].b;
    for (int j = k + 1; j < n; j++)
      rhs -= rows[k].a[j] * result[order[j]];
    result[order[k]] = rhs / rows[k].a[k];
  }
  return result;
}

Wheels regress(const System &rows, int n, bool robust) {
  Vec w(rows.size(), 1.), err(rows.size());
  Wheels p{};
  for (int step = 0; step < (robust ? 30 : 1); step++) {
    auto next = solve(rows, w, n);
    double change = 0;
    for (int j = 0; j < n; j++)
      change = std::max(change, std::abs(next[j] - p[j]));
    p = next;
    if (!robust || change < 1e-12)
      break;
    for (size_t i = 0; i < rows.size(); i++)
      err[i] = std::abs(dot(rows[i].a, p) - rows[i].b);
    Vec temp = err;
    auto mid = temp.begin() + temp.size() / 2;
    std::nth_element(temp.begin(), mid, temp.end());
    // Huber IRLS with scale from the median absolute residual about zero.
    double threshold = std::max(1e-12, 1.345 * (*mid) / .67448975);
    for (size_t i = 0; i < rows.size(); i++)
      w[i] = err[i] > threshold ? threshold / err[i] : 1.;
  }
  return p;
}

struct Geometry {
  Wheels radii;
  double span;
};
double positive(double x) {
  if (!std::isfinite(x) || x <= 0)
    throw runtime_error("expected positive geometry; check units, wheel signs "
                        "and yaw excitation");
  return x;
}
Geometry calibrate(const Log &log, const Layout &f, bool robust) {
  System xy, turn;
  for (size_t i = 1; i < log.size(); i++) {
    auto d = delta(log[i - 1].pose, log[i].pose);
    auto x = coeff(log, i, f.x), y = coeff(log, i, f.y);
    if (dot(x, x) > 0)
      xy.push_back({x, d.x});
    if (dot(y, y) > 0)
      xy.push_back({y, d.y});
  }
  auto radii = regress(xy, f.n, robust);
  for (int j = 0; j < f.n; j++)
    positive(radii[j]);
  // Fit inverse span so reference yaw noise is on the observation side.
  double total = 0, rot = 0;
  for (size_t i = 1; i < log.size(); i++) {
    const double u = dot(coeff(log, i, f.turn), radii);
    const double a = wrap(log[i].pose.a - log[i - 1].pose.a);
    total += std::abs(dot(coeff(log, i, f.x), radii)) +
             std::abs(dot(coeff(log, i, f.y), radii));
    rot += std::abs(u);
    if (u != 0)
      turn.push_back({{u}, a});
  }
  if (rot <= total * 1e-3)
    throw runtime_error("insufficient rotation for span calibration");
  return {radii, positive(1. / positive(regress(turn, 1, robust)[0]))};
}

void report(const std::string &label, const Log &log, const Layout &f,
            Geometry g) {
  Pose p = log.front().pose;
  double pos = 0, yaw = 0;
  for (size_t i = 1; i < log.size(); i++) {
    Pose u{dot(coeff(log, i, f.x), g.radii), dot(coeff(log, i, f.y), g.radii),
           dot(coeff(log, i, f.turn), g.radii) / g.span};
    p = advance(p, u);
    const auto &q = log[i].pose;
    const double dx = p.x - q.x, dy = p.y - q.y, da = wrap(p.a - q.a);
    pos += dx * dx + dy * dy;
    yaw += da * da;
  }
  if (!std::isfinite(pos) || !std::isfinite(yaw))
    throw runtime_error("non-finite evaluation");
  std::cout << label;
  for (int j = 0; j < f.n; j++)
    std::cout << ',' << g.radii[j];
  std::cout << ',' << g.span << ',' << std::sqrt(pos / (log.size() - 1)) << ','
            << std::sqrt(yaw / (log.size() - 1)) << '\n';
}
} // namespace

int main(int argc, char **argv) try {
  bool robust = true;
  if (argc > 1 && std::string(argv[argc - 1]) == "--ols") {
    robust = false;
    argc--;
  }
  if (argc != 4 && argc != 6)
    throw runtime_error("usage: drive_id diff|mecanum|omni3 train.csv test.csv "
                        "[nominal_radius_m nominal_span_m] [--ols]");
  auto f = layout(argv[1]);
  auto train = load(argv[2], f.n), test = load(argv[3], f.n);
  if (std::filesystem::equivalent(argv[2], argv[3]))
    throw runtime_error("provide separate train and test files");
  auto g = calibrate(train, f, robust);
  std::cout << std::setprecision(12) << "source,split," << f.header
            << ",position_rmse_m,yaw_rmse_rad\n";
  if (argc == 6) {
    Geometry nominal{{}, positive(number(argv[5]))};
    nominal.radii.fill(positive(number(argv[4])));
    report("nominal,train", train, f, nominal);
    report("nominal,test", test, f, nominal);
  }
  report("fitted,train", train, f, g);
  report("fitted,test", test, f, g);
  return 0;
} catch (const std::exception &e) {
  std::cerr << e.what() << '\n';
  return 1;
}
