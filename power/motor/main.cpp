// Offline equivalent-DC motor identification. No bus current or battery
// voltage is substituted for motor-side current or winding voltage here.
#include "model.hpp"
#include <algorithm>
#include <array>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <vector>

namespace {
using namespace std;
using motor::Model;
constexpr char usage[] =
    "motor_id [--fixed-profile FILE] train.csv test.csv motor.csv\n"
    "header: time,current,omega,voltage,temperature,ambient[,torque]\n"
    "units: s,A,rad/s,V,degC,degC[,electromagnetic N*m]";

struct Sample {
  double time, current, omega, voltage, temperature, ambient, torque;
};
struct Log {
  vector<Sample> samples;
  bool torque = false;
  double low = numeric_limits<double>::infinity(), high = -low;
};

Log read_log(const string &path) {
  ifstream in(path);
  string line;
  if (!getline(in, line))
    throw runtime_error("cannot read " + path);
  if (!line.empty() && line.back() == '\r')
    line.pop_back();
  string header = "time,current,omega,voltage,temperature,ambient";
  Log log;
  log.torque = line == header + ",torque";
  if (line != header && !log.torque)
    throw runtime_error(usage);

  while (getline(in, line)) {
    istringstream row(line);
    auto error = runtime_error(path + ":" + to_string(log.samples.size() + 2) +
                               " invalid sample, check units and timestamps");
    auto number = [&](bool first = false) {
      char comma;
      double x;
      if ((!first && (!(row >> comma) || comma != ',')) || !(row >> x) ||
          !isfinite(x))
        throw error;
      return x;
    };
    Sample x{number(true),
             number(),
             number(),
             number(),
             number(),
             number(),
             log.torque ? number() : 0};
    char trailing;
    if (row >> trailing || x.temperature <= -273.15 || x.ambient <= -273.15 ||
        (!log.samples.empty() && !(x.time > log.samples.back().time)))
      throw error;
    log.low = min(log.low, x.temperature);
    log.high = max(log.high, x.temperature);
    log.samples.push_back(x);
  }
  if (in.bad() || log.samples.size() < 2)
    throw runtime_error(path + ": need at least two samples");
  return log;
}

using Vec = array<double, 4>;

// Streaming Givens rotations for the 2- and 4-column regressions. Check
// scale-free independence before damping or conversion to physical units.
struct QR {
  int n;
  array<Vec, 4> r{};
  Vec rhs{};
  explicit QR(int n) : n(n) {}
  void add(Vec x, double y) {
    for (int i = 0; i < n; ++i) {
      if (x[i] == 0)
        continue;
      const double h = hypot(r[i][i], x[i]), c = r[i][i] / h, s = x[i] / h;
      auto rotate = [&](double &u, double &v) {
        const double tmp = c * u + s * v;
        v = c * v - s * u;
        u = tmp;
      };
      for (int j = i; j < n; ++j)
        rotate(r[i][j], x[j]);
      rotate(rhs[i], y);
    }
  }
  Vec solve(const string &stage) const {
    Vec x{};
    for (int i = n - 1; i >= 0; --i) {
      double length = 0;
      for (int j = 0; j <= i; ++j)
        length = hypot(length, r[j][i]);
      if (!(r[i][i] > 1e-6 * length))
        throw runtime_error(stage + ": insufficient independent excitation");
      x[i] = rhs[i];
      for (int j = i + 1; j < n; ++j)
        x[i] -= r[i][j] * x[j];
      x[i] /= r[i][i];
      if (!isfinite(x[i]))
        throw runtime_error(stage + ": nonfinite coefficient");
    }
    return x;
  }
};

// Fit U = I R(T) + K(T) omega and, when observed, tau_em = I K(T).
// RMS weighting gives the voltage and torque channels comparable scales.
Model electrical(const Log &log, bool thermal) {
  double u_norm = 0, tau_norm = 0;
  for (const auto &s : log.samples) {
    u_norm = hypot(u_norm, s.voltage);
    tau_norm = hypot(tau_norm, s.torque);
  }
  if (!(u_norm > 0) || (log.torque && !(tau_norm > 0)))
    throw runtime_error("empty voltage or torque signal");
  QR qr(thermal ? 4 : 2);
  for (const auto &s : log.samples) {
    const double t = s.temperature - 25;
    auto equation = [&](double i, double w, double y, double scale) {
      qr.add({i / scale, w / scale, i * t / scale, w * t / scale}, y / scale);
    };
    equation(s.current, s.omega, s.voltage, u_norm);
    if (log.torque)
      equation(0, s.current, s.torque, tau_norm);
  }
  auto b = qr.solve("electrical model");
  if (!(b[0] > 0 && b[1] > 0))
    throw runtime_error("nonpositive motor resistance or K at 25 C");
  Model m{b[0], b[2] / b[0], b[1], b[3] / b[1], 1, 1};
  m.validate();
  for (double t : {log.low, log.high})
    if (!(m.resistance(t) > 0 && m.constant(t) > 0))
      throw runtime_error("nonphysical motor model across training range");
  return m;
}

using Trace = vector<Sample>;

// Integral initialization avoids differentiating noisy winding temperatures.
// Each prefix gives C*(T(t)-T0) + h*integral(T-A) = integral(I^2 R(T)).
void initialize_heat(const Trace &s, Model &m) {
  double excess = 0, loss = 0;
  QR qr(2);
  for (size_t i = 0; i + 1 < s.size(); i++) {
    const double dt = s[i + 1].time - s[i].time;
    const double avg_t = .5 * (s[i + 1].temperature + s[i].temperature);
    excess += dt * (avg_t - s[i].ambient);
    loss += dt * s[i].current * s[i].current * m.resistance(avg_t);
    qr.add({s[i + 1].temperature - s.front().temperature, excess}, loss);
  }
  auto x = qr.solve("heat balance");
  m.capacity = x[0];
  m.cooling = x[1];
  m.validate();
}

using Series = vector<double>;
Series rollout(const Trace &s, const Model &m) {
  Series t(s.size());
  t.front() = s.front().temperature;
  for (size_t i = 0; i + 1 < s.size(); ++i) {
    t[i + 1] =
        m.advance(t[i], s[i].ambient, s[i].current, s[i + 1].time - s[i].time);
    if (!isfinite(t[i + 1]))
      return {};
  }
  return t;
}

double heat_error(const Trace &s, const Series &t) {
  if (t.empty())
    return numeric_limits<double>::infinity();
  double norm = 0;
  for (size_t i = 1; i < t.size(); ++i)
    norm = hypot(norm, t[i] - s[i].temperature);
  return norm / sqrt(double(t.size() - 1));
}

// Minimize the full, non-restarted thermal rollout error. Log coordinates
// guarantee C,h > 0. The exact constant-input step handles irregular sampling.
void refine_heat(const Trace &s, Model &m) {
  for (int iteration = 0; iteration < 20; ++iteration) {
    constexpr double d = 1e-5;
    auto c = m, h = m;
    c.capacity *= exp(d);
    h.cooling *= exp(d);
    auto t = rollout(s, m), tc = rollout(s, c), th = rollout(s, h);
    const double initial = heat_error(s, t);
    if (!isfinite(initial) || tc.empty() || th.empty())
      throw runtime_error("unstable thermal trajectory");
    QR qr(2);
    for (size_t i = 1; i < s.size(); ++i)
      qr.add({(tc[i] - t[i]) / d, (th[i] - t[i]) / d}, s[i].temperature - t[i]);
    auto dx = qr.solve("thermal sensitivities");
    bool accepted = false;
    for (double step = 1; step >= 1e-5; step *= .5) {
      auto next = m;
      next.capacity *= exp(clamp(step * dx[0], -1., 1.));
      next.cooling *= exp(clamp(step * dx[1], -1., 1.));
      const double error = heat_error(s, rollout(s, next));
      if (error < initial) {
        m = next;
        accepted = true;
        if (initial - error < 1e-10)
          return;
        break;
      }
    }
    if (!accepted)
      return;
  }
  cerr << "warning: reached thermal iteration limit\n";
}

Model fit(const Log &train, bool thermal) {
  auto m = electrical(train, thermal);
  initialize_heat(train.samples, m);
  refine_heat(train.samples, m);
  m.validate();
  if (thermal && (m.alpha <= 0 || m.beta > 0))
    cerr << "warning: check temperature coefficient signs against motor data\n";
  return m;
}

void evaluate(ostream &out, const string &split, const string &label,
              const Log &log, const Model &m) {
  const auto &s = log.samples;
  auto t = rollout(s, m);
  const double temperature_error = heat_error(s, t);
  if (!isfinite(temperature_error))
    throw runtime_error("nonphysical thermal rollout in " + split);
  double v = 0, p = 0, tau = 0, copper = 0, work = 0, measured = 0;
  for (size_t i = 0; i < s.size(); ++i) {
    const auto &x = s[i];
    const double k = m.constant(t[i]);
    const double u = m.resistance(t[i]) * x.current + k * x.omega;
    const double torque = k * x.current;
    v = hypot(v, u - x.voltage);
    p = hypot(p, (u - x.voltage) * x.current);
    if (log.torque)
      tau = hypot(tau, torque - x.torque);
    // Left endpoint quadrature, preserving signs during generating intervals.
    if (i + 1 < s.size()) {
      double hours = (s[i + 1].time - x.time) / 3600.;
      copper += x.current * x.current * m.resistance(t[i]) * hours;
      work += torque * x.omega * hours;
      measured += x.voltage * x.current * hours;
    }
  }
  for (double value : {v, p, tau, copper, work, measured, copper + work})
    if (!isfinite(value))
      throw runtime_error("nonfinite metric in " + split);
  double scale = sqrt(double(s.size()));
  out << split << ',' << label << ',' << s.size() << ',' << v / scale << ','
      << p / scale << ',' << temperature_error << ',';
  if (log.torque)
    out << tau / scale;
  out << ',' << measured << ',' << copper + work << ',' << copper << ',' << work
      << '\n';
}

void distinct(const string &left, const string &right) {
  if (filesystem::weakly_canonical(filesystem::absolute(left)) ==
          filesystem::weakly_canonical(filesystem::absolute(right)) ||
      (filesystem::exists(left) && filesystem::exists(right) &&
       filesystem::equivalent(left, right)))
    throw runtime_error("input and output paths must be distinct");
}
} // namespace

int main(int argc, char **argv) try {
  if (argc == 2 && string(argv[1]) == "--help") {
    cout << usage << '\n';
    return 0;
  }
  int start = 1;
  string baseline;
  if (argc == 6 && string(argv[1]) == "--fixed-profile") {
    baseline = argv[2];
    start = 3;
  }
  if (argc - start != 3)
    throw runtime_error(usage);
  const string a = argv[start], b = argv[start + 1], profile = argv[start + 2];
  vector<string> paths{a, b, profile};
  if (!baseline.empty())
    paths.push_back(baseline);
  for (size_t i = 0; i < paths.size(); ++i)
    for (size_t j = 0; j < i; ++j)
      distinct(paths[i], paths[j]);

  const auto train = read_log(a), test = read_log(b);
  if (train.samples.size() < 8 || train.high - train.low < 3 - 1e-8)
    throw runtime_error(
        "need at least 8 training samples with >=3 C temperature span");
  if (test.low < train.low - 1e-8 || test.high > train.high + 1e-8)
    cerr << "warning: test temperatures outside training range [" << train.low
         << ", " << train.high << "] degC\n";
  auto m = fit(train, true), fixed = fit(train, false);
  ostringstream out;
  out << setprecision(14)
      << "split,model,samples,voltage_rmse_V,power_rmse_W,temperature_rmse_C,"
         "torque_rmse_Nm,measured_Wh,predicted_Wh,copper_Wh,electromagnetic_"
         "Wh\n";
  for (bool training : {true, false}) {
    const string label = training ? "train" : "test";
    const auto &log = training ? train : test;
    evaluate(out, label, "fixed", log, fixed);
    evaluate(out, label, "thermal", log, m);
  }
  motor::save(m, profile);
  if (!baseline.empty())
    motor::save(fixed, baseline);
  cout << out.str();
  return 0;
} catch (const exception &e) {
  cerr << "motor_id: " << e.what() << '\n';
  return 1;
}
