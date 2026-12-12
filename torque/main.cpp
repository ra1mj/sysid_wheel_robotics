// Independent-axis inverse dynamics from measured motion and signed torque.
#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <numeric>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
using namespace std;
constexpr char usage[] =
    "torque_id [--method ols|huber|rls] [--forget 0.995] [--gravity] "
    "[--window 5] [--min-speed 0.02] train.csv test.csv";

struct Options {
  string method = "huber";
  double forget = 1, min_speed = .02;
  size_t window = 5;
  bool gravity = false, explicit_window = false;
  vector<string> paths;
};

double number(const string &s) {
  size_t used = 0;
  double value = stod(s, &used);
  if (!isfinite(value) || used != s.size())
    throw runtime_error("expected finite number");
  return value;
}

Options parse(int argc, char **argv) {
  Options o;
  bool explicit_forget = false;
  for (int i = 1; i < argc; ++i) {
    string arg = argv[i];
    auto next = [&]() {
      if (++i == argc)
        throw runtime_error(usage);
      return string(argv[i]);
    };
    if (arg == "--method")
      o.method = next();
    else if (arg == "--forget") {
      o.forget = number(next());
      explicit_forget = true;
    } else if (arg == "--gravity")
      o.gravity = true;
    else if (arg == "--window") {
      double n = number(next());
      if (n < 1 || n > 1e9 || n != floor(n))
        throw runtime_error("expected positive integer window");
      o.window = static_cast<size_t>(n);
      o.explicit_window = true;
    } else if (arg == "--min-speed")
      o.min_speed = number(next());
    else if (arg.empty() || arg[0] == '-')
      throw runtime_error(usage);
    else
      o.paths.push_back(arg);
  }
  if (o.method == "rls" && !explicit_forget)
    o.forget = .995;
  if (o.paths.size() != 2 || o.min_speed < 0 || o.forget <= 0 || o.forget > 1 ||
      (explicit_forget && o.method != "rls") ||
      (o.method != "ols" && o.method != "rls" && o.method != "huber"))
    throw runtime_error(usage);
  if (filesystem::equivalent(o.paths[0], o.paths[1]))
    throw runtime_error("provide separate train and test files");
  return o;
}

struct Sample {
  double t, q, v, tau, a;
};
struct Log {
  map<string, vector<Sample>> joints;
  bool direct;
};

Log read_log(const string &path) {
  ifstream in(path);
  if (!in)
    throw runtime_error("cannot open " + path);
  Log log{};
  size_t line_num = 0;
  for (string line; getline(in, line);) {
    ++line_num;
    if (!line.empty() && line.back() == '\r')
      line.pop_back();
    if (line_num == 1) {
      log.direct = line == "time,joint,q,dq,tau,ddq";
      if (!log.direct && line != "time,joint,q,dq,tau")
        throw runtime_error(path +
                            ": expected header time,joint,q,dq,tau[,ddq]");
      continue;
    }
    try {
      istringstream stream(line);
      vector<string> fields;
      for (string s; getline(stream, s, ',');)
        fields.push_back(s);
      if (fields.size() != (log.direct ? 6u : 5u) || line.back() == ',' ||
          fields[1].empty() || fields[1].find_first_of(" \"\t") != string::npos)
        throw runtime_error("invalid CSV record");
      auto &samples = log.joints[fields[1]];
      Sample s{number(fields[0]), number(fields[2]), number(fields[3]),
               number(fields[4]), log.direct ? number(fields[5]) : 0};
      if (!samples.empty() && s.t <= samples.back().t)
        throw runtime_error("time must increase for " + fields[1]);
      samples.push_back(s);
    } catch (const exception &e) {
      throw runtime_error(path + ":" + to_string(line_num) + " " + e.what());
    }
  }
  if (log.joints.empty() || in.bad())
    throw runtime_error("empty or unreadable file " + path);
  return log;
}

// Columns: inertia, viscous friction, Coulomb friction, bias, gravity pair.
// The last column holds the observed torque.
using Row = array<double, 7>;
using Equations = vector<Row>;
Row point(const Sample &s) {
  return {s.a, s.v, copysign(1., s.v), 1., sin(s.q), cos(s.q), s.tau};
}

Equations equations(const vector<Sample> &log, bool direct, const Options &o) {
  Equations rows;
  if (direct) {
    for (const auto &s : log)
      if (abs(s.v) > o.min_speed)
        rows.push_back(point(s));
  } else {
    // Average the dynamics over each window. The acceleration integral
    // equals the change in velocity; no per-sample differentiation needed.
    for (size_t i = 0; i + o.window < log.size(); i += o.window) {
      const auto &start = log[i], &end = log[i + o.window];
      double duration = end.t - start.t;
      Row row{};
      bool moving = true;
      for (size_t k = i; k <= i + o.window; ++k) {
        const auto &s = log[k];
        if (abs(s.v) <= o.min_speed || signbit(s.v) != signbit(start.v)) {
          moving = false;
          break;
        }
        // Trapezoid weights also work for irregular sampling.
        double left = k == i ? 0 : (s.t - log[k - 1].t);
        double right = k == i + o.window ? 0 : (log[k + 1].t - s.t);
        Row x = point(s);
        for (size_t j = 1; j < row.size(); ++j)
          row[j] += x[j] * ((left + right) / duration * .5);
      }
      row[0] = (end.v - start.v) / duration;
      if (moving)
        rows.push_back(row);
    }
  }
  if (rows.empty())
    throw runtime_error("no moving samples; check speed threshold or window");
  return rows;
}

struct Fit {
  Row beta{};
  double condition;
};

// QR-based square-root RLS. Each update rotates one new equation into
// the triangular factor of [X | y]. Forgetting scales *both* X and y.
class Factor {
  array<Row, 6> r{};
  int n;

  Row solve(Row rhs) const {
    for (int j = n - 1; j >= 0; --j) {
      for (int k = j + 1; k < n; ++k)
        rhs[j] -= r[j][k] * rhs[k];
      rhs[j] /= r[j][j];
    }
    return rhs;
  }

public:
  explicit Factor(int columns) : n(columns) {}
  void add(Row x, double weight, double forget) {
    for (double &v : x)
      v *= sqrt(weight);
    for (int j = 0; j < n; ++j) {
      for (double &v : r[j])
        v *= sqrt(forget);
      if (x[j] == 0)
        continue;
      double norm = hypot(r[j][j], x[j]);
      double c = r[j][j] / norm, s = x[j] / norm;
      for (int k = j; k <= 6; ++k) {
        double old = r[j][k];
        r[j][k] = c * old + s * x[k];
        x[k] = c * x[k] - s * old;
      }
    }
  }

  Fit finish() const {
    // Condition number in infinity norm of R with unit-length columns.
    // Normalize so the check is independent of measurement units.
    constexpr auto singular =
        "insufficient excitation: vary speed, direction, acceleration and pose";
    Row scale{}, sums{}, inverse_sums{}, rhs{};
    for (int j = 0; j < n; ++j) {
      for (int i = 0; i <= j; ++i)
        scale[j] = hypot(scale[j], r[i][j]);
      if (!isfinite(scale[j]) || !(r[j][j] > 1e-10 * scale[j]))
        throw runtime_error(singular);
      rhs[j] = r[j][6];
    }
    for (int j = 0; j < n; ++j) {
      Row e{};
      e[j] = 1;
      auto column = solve(e);
      for (int i = 0; i < n; ++i) {
        sums[i] += abs(r[i][j]) / scale[j];
        inverse_sums[i] += abs(column[i]) * scale[i];
      }
    }
    double condition = *max_element(sums.begin(), sums.end()) *
                       *max_element(inverse_sums.begin(), inverse_sums.end());
    if (!isfinite(condition) || condition > 1e8)
      throw runtime_error(singular);
    return {solve(rhs), condition};
  }
};

double error(const Row &x, const Row &b) {
  double residual = inner_product(x.begin(), x.begin() + 6, b.begin(), -x[6]);
  if (!isfinite(residual))
    throw runtime_error("non-finite residual; check units and data");
  return residual;
}

double median(vector<double> x) {
  auto middle = x.begin() + x.size() / 2;
  nth_element(x.begin(), middle, x.end());
  return x.size() % 2 ? *middle
                      : .5 * (*middle + *max_element(x.begin(), middle));
}

Fit estimate(const Equations &rows, const Options &o) {
  int n = o.gravity ? 6 : 4;
  Factor qr(n);
  for (const auto &row : rows)
    qr.add(row, 1., o.forget);
  Fit fit = qr.finish();
  if (o.method != "huber")
    return fit;

  for (int iter = 0; iter < 50; ++iter) {
    vector<double> residuals;
    for (const auto &row : rows)
      residuals.push_back(error(row, fit.beta));
    double center = median(residuals);
    for (double &v : residuals)
      v = abs(v - center);
    double cutoff = max(1e-12, 1.345 * 1.4826 * median(residuals));
    Factor weighted(n);
    for (const auto &row : rows) {
      double magnitude = abs(error(row, fit.beta));
      weighted.add(row, magnitude <= cutoff ? 1. : cutoff / magnitude, 1.);
    }
    auto next = weighted.finish();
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

double rmse(const Equations &rows, const Row &beta) {
  double norm = 0;
  for (const auto &x : rows)
    norm = hypot(norm, error(x, beta));
  return norm / sqrt(static_cast<double>(rows.size()));
}

} // namespace

int main(int argc, char **argv) try {
  if (argc == 2 && string(argv[1]) == "--help") {
    cout << usage << '\n';
    return 0;
  }
  auto opts = parse(argc, argv);
  auto train = read_log(opts.paths[0]), test = read_log(opts.paths[1]);
  if (train.direct != test.direct || train.joints.size() != test.joints.size())
    throw runtime_error("train and test need matching headers and joints");
  if (train.direct && opts.explicit_window)
    throw runtime_error("--window is for logs without ddq");

  ostringstream out;
  out << setprecision(14)
      << "joint,method,inertia,damping,coulomb,bias,gravity_sin,gravity_cos,"
         "physical,condition,train_count,test_count,train_rmse,test_rmse\n";
  for (const auto &[name, samples] : train.joints) {
    try {
      if (!test.joints.count(name))
        throw runtime_error("missing joint in test");
      auto x = equations(samples, train.direct, opts);
      Fit fit = estimate(x, opts);
      auto validation = equations(test.joints.at(name), test.direct, opts);
      const Row &b = fit.beta;
      bool physical = b[0] > 0 && b[1] >= 0 && b[2] >= 0;
      if (!physical)
        cerr << name
             << ": nonphysical inertia or friction; inspect data and model\n";
      out << name << ',' << opts.method;
      for (int j = 0; j < 6; ++j)
        out << ',' << b[j];
      out << ',' << physical << ',' << fit.condition << ',' << x.size() << ','
          << validation.size() << ',' << rmse(x, b) << ','
          << rmse(validation, b) << '\n';
    } catch (const exception &e) {
      throw runtime_error(name + ": " + e.what());
    }
  }
  cout << out.str();
  return 0;
} catch (const exception &e) {
  cerr << "torque_id: " << e.what() << '\n';
  return 1;
}
