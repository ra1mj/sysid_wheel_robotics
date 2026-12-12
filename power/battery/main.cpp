#include "model.hpp"
#include <algorithm>
#include <array>
#include <filesystem>
#include <iostream>
#include <limits>
#include <vector>

namespace {
using namespace std;
using battery::Model;
const char *usage =
    R"(battery_id fit train.csv test.csv profile.csv [--train more.csv] [--rc]
               [--tau-min seconds --tau-max seconds] [--isothermal] [--fixed-resistance]
battery_id predict profile.csv log.csv
battery_id thermal profile.csv heat_train.csv heat_test.csv
  Thermal CSV substitutes ambient (deg C) for voltage.
CSV header: time,soc,temperature,current,voltage (seconds, fraction, deg C, A, V).
Discharge current is positive. Each trace starts at zero polarization.
Only predict accepts inputs without the final voltage column.
)";
struct Sample {
  double time, soc, temp, i, v, ambient;
};
struct Trace {
  vector<Sample> rows;
  bool measured;
};
struct Options {
  bool rc = false, thermal = true, varying = true;
  double low = .1, high = 300;
};
Trace readTrace(const string &path, bool training, bool thermal = false) {
  ifstream f(path);
  string header;
  if (!getline(f, header))
    throw runtime_error("cannot read " + path);
  if (!header.empty() && header.back() == '\r')
    header.pop_back();
  string inputs = "time,soc,temperature,current";
  Trace t{{}, header == inputs + ",voltage"};
  if (thermal) {
    if (header != inputs + ",ambient")
      throw runtime_error("expected CSV header " + inputs + ",ambient");
  } else if (!t.measured && (training || header != inputs))
    throw runtime_error("expected CSV header " + inputs + ",voltage");
  for (string line; getline(f, line);) {
    Sample s{};
    istringstream row(line);
    auto bad = runtime_error(path + ":" + to_string(t.rows.size() + 2) +
                             " invalid battery telemetry");
    char sep;
    auto number = [&](double &x, bool first = false) {
      if ((!first && (!(row >> sep) || sep != ',')) || !(row >> x) ||
          !isfinite(x))
        throw bad;
    };
    number(s.time, true);
    number(s.soc);
    number(s.temp);
    number(s.i);
    if (thermal)
      number(s.ambient);
    if (t.measured)
      number(s.v);
    if (s.temp <= -273.15 || (thermal && s.ambient <= -273.15))
      throw bad;
    if ((row >> sep) || s.soc < 0 || s.soc > 1 || (t.measured && s.v <= 0) ||
        (!t.rows.empty() && (!(s.time > t.rows.back().time) ||
                             !isfinite(s.time - t.rows.back().time))))
      throw bad;
    t.rows.push_back(s);
  }
  if (f.bad() || t.rows.size() < (training ? 2 : 1))
    throw runtime_error("empty, too short or unreadable log: " + path);
  return t;
}

using Row = array<double, 8>;
// Streaming Givens QR. For a fixed time constant the OCV, resistance,
// and polarization terms are linear. The last column is measured voltage.
struct Regression {
  array<Row, 7> upper{};
  int n;
  double rss = 0.;
  size_t count = 0;
  explicit Regression(int cols) : n(cols) {}
  void add(Row row) {
    for (int j = 0; j < n; j++) {
      double a = upper[j][j], b = row[j];
      if (!b)
        continue;
      double h = hypot(a, b), c = a / h, s = b / h;
      upper[j][j] = h;
      for (int k = j + 1; k <= n; k++) {
        double top = upper[j][k];
        upper[j][k] = c * top + s * row[k];
        row[k] = c * row[k] - s * top;
      }
    }
    rss += row[n] * row[n];
    ++count;
  }
  Row solve() const {
    if (count <= size_t(n))
      throw runtime_error("too few training samples");
    Row x{};
    for (int j = n - 1; j >= 0; j--) {
      double b = upper[j][n], scale = 0;
      for (int k = 0; k <= j; k++)
        scale = hypot(scale, upper[k][j]);
      if (!(abs(upper[j][j]) > 1e-7 * scale))
        throw runtime_error("rank deficient: vary SOC, temperature and current "
                            "independently or reduce model");
      for (int k = j + 1; k < n; k++)
        b -= upper[j][k] * x[k];
      x[j] = b / upper[j][j];
    }
    return x;
  }
};
struct Solution {
  Model model;
  double loss = numeric_limits<double>::infinity();
};
Solution solve(const vector<Trace> &train, const Options &o, double tau) {
  Model m;
  m.soc_min = 1;
  m.soc_max = 0;
  m.temp_min = m.temp_max = train.front().rows.front().temp;
  int n = 3 + o.thermal + o.varying * (1 + o.thermal) + o.rc;
  Regression qr(n);
  for (auto &trace : train) {
    double filtered = 0;
    for (size_t j = 0; j < trace.rows.size(); j++) {
      auto &x = trace.rows[j];
      m.soc_min = min(m.soc_min, x.soc);
      m.soc_max = max(m.soc_max, x.soc);
      m.temp_min = min(m.temp_min, x.temp);
      m.temp_max = max(m.temp_max, x.temp);
      if (o.rc && j) {
        auto &prev = trace.rows[j - 1];
        filtered += -expm1(-(x.time - prev.time) / tau) * (prev.i - filtered);
      }
      Row r{};
      int k = 0;
      r[k++] = 1;
      r[k++] = x.soc - .5;
      if (o.thermal)
        r[k++] = x.temp - 25;
      r[k++] = -x.i;
      if (o.varying) {
        r[k++] = -x.i * (x.soc - .5);
        if (o.thermal)
          r[k++] = -x.i * (x.temp - 25);
      }
      if (o.rc)
        r[k++] = -filtered;
      r[k] = x.v;
      qr.add(r);
    }
  }
  auto beta = qr.solve();
  int k = 0;
  m.ocv = beta[k++];
  m.ocv_soc = beta[k++];
  if (o.thermal)
    m.ocv_temp = beta[k++];
  m.r0 = beta[k++];
  if (o.varying) {
    m.r0_soc = beta[k++];
    if (o.thermal)
      m.r0_temp = beta[k++];
  }
  if (o.rc) {
    m.rp = beta[k];
    m.tau = tau;
    if (m.rp < 1e-8)
      throw runtime_error("no positive RC contribution; try without --rc");
  }
  m.validate();
  return {m, qr.rss / qr.count};
}
// Minimize a scalar profile over a logarithmic time-constant grid, then
// refine locally by golden-section search. Both electrical and thermal
// profiles are fit exclusively to training records.
template <class Loss>
double bestTau(double minimum, double maximum, Loss loss) {
  double best = std::numeric_limits<double>::infinity(), center = 0;
  auto trial = [&](double logTau) {
    double f = loss(exp(logTau));
    if (f < best) {
      best = f;
      center = logTau;
    }
    return f;
  };
  const int grid = 40;
  const double low = log(minimum), high = log(maximum), h = (high - low) / grid;
  for (int j = 0; j <= grid; j++)
    trial(low + j * h);
  if (!isfinite(best))
    throw runtime_error("no valid time constant: check rank, current sign, "
                        "excitation and bounds");
  double a = max(low, center - h), b = min(high, center + h);
  const double k = .6180339887498949;
  double u = b - k * (b - a), v = a + k * (b - a);
  double fu = trial(u), fv = trial(v);
  for (int j = 0; j < 30; j++) {
    if (fu <= fv) {
      b = v;
      v = u;
      fv = fu;
      u = b - k * (b - a);
      fu = trial(u);
    } else {
      a = u;
      u = v;
      fu = fv;
      v = a + k * (b - a);
      fv = trial(v);
    }
  }
  return exp(center);
}
Solution fit(const vector<Trace> &train, const Options &o) {
  if (!o.rc)
    return solve(train, o, 1);
  double tau = bestTau(o.low, o.high, [&](double t) {
    try {
      return solve(train, o, t).loss;
    } catch (const runtime_error &) {
      return numeric_limits<double>::infinity();
    }
  });
  if (tau < 1.001 * o.low || tau > .999 * o.high)
    cerr << "warning: tau near search boundary, check dynamic excitation and "
            "timescale\n";
  return solve(train, o, tau);
}

double heat(const Model &m, const Sample &x, double temperature, double vp) {
  double r = m.resistance(x.soc, temperature);
  double watts = r * x.i * x.i + (m.rp > 0 ? vp * vp / m.rp : 0.);
  if (!(r > 0 && isfinite(watts)))
    throw runtime_error("invalid thermal forcing");
  return watts;
}

struct Thermal {
  double tau, cooling;
};
Thermal fitHeat(const Model &m, const Trace &t) {
  if (t.rows.size() < 4)
    throw runtime_error("need temperature transients");
  struct Step {
    double dt, ambient, heat, end;
  };
  vector<Step> steps;
  double vp = 0;
  for (size_t i = 1; i < t.rows.size(); i++) {
    const auto &x = t.rows[i - 1];
    double dt = t.rows[i].time - x.time;
    steps.push_back({dt, x.ambient, heat(m, x, x.temp, vp), t.rows[i].temp});
    vp = m.polarize(vp, x.i, dt);
  }
  // For fixed tau, T = baseline(tau) + filtered_heat(tau)/cooling.
  // Temperature enters R0 via the measured training trace. Evaluation
  // replaces it with predicted temperature after the initial sample.
  double cooling = 0;
  auto loss = [&](double tau) {
    double base = t.rows.front().temp, q = 0, xx = 0, xy = 0;
    for (auto &s : steps) {
      double f = -expm1(-s.dt / tau);
      base += f * (s.ambient - base);
      q += f * (s.heat - q);
      xx += q * q;
      xy += q * (s.end - base);
    }
    if (!(xx > 0 && xy > 0))
      return numeric_limits<double>::infinity();
    cooling = xx / xy;
    double temp = t.rows.front().temp, rss = 0;
    for (auto &s : steps) {
      temp += -expm1(-s.dt / tau) * (s.ambient + s.heat / cooling - temp);
      rss += pow(temp - s.end, 2);
    }
    return rss;
  };
  double tau = bestTau(1., 86400., loss);
  if (tau < 1.001 || tau > 86313.)
    throw runtime_error("thermal tau at search limit: collect both heating and "
                        "cooling transients");
  loss(tau); // reset the linear coefficient at the selected time constant
  // Distinguish heat-input gain from the thermal time constant using the
  // local Jacobian of the two log parameters. Both must affect the data.
  double temp = t.rows.front().temp, dtau = 0, dk = 0, xx = 0, xy = 0, yy = 0;
  for (auto &s : steps) {
    double z = s.dt / tau, f = -expm1(-z),
           drive = s.ambient + s.heat / cooling - temp;
    dtau = (1 - f) * dtau - z * exp(-z) * drive;
    dk = (1 - f) * dk - f * s.heat / cooling;
    temp += f * drive;
    xx += dtau * dtau;
    xy += dtau * dk;
    yy += dk * dk;
  }
  if (!(xx > 0 && yy > 0 && xy * xy < (1. - 1.e-6) * xx * yy && cooling > 0 &&
        isfinite(tau * cooling)))
    throw runtime_error("rank deficient thermal transient");
  return {tau, cooling};
}
void reportHeat(const Model &m, const Trace &t, const Thermal &p,
                const string &split) {
  double vp = 0, temp = t.rows.front().temp, err2 = 0, base2 = 0;
  size_t outside = 0;
  for (size_t k = 1; k < t.rows.size(); k++) {
    const auto &x = t.rows[k - 1];
    double dt = t.rows[k].time - x.time;
    outside += !m.covers(x.soc, temp);
    double watts = heat(m, x, temp, vp);
    temp += -expm1(-dt / p.tau) * (x.ambient + watts / p.cooling - temp);
    vp = m.polarize(vp, x.i, dt);
    err2 += pow(temp - t.rows[k].temp, 2);
    base2 += pow(t.rows.front().temp - t.rows[k].temp, 2);
  }
  if (!isfinite(err2 + base2))
    throw runtime_error("nonfinite temperature prediction");
  if (outside)
    cerr << "warning: " << split << " thermal extrapolation over " << outside
         << " intervals\n";
  double n = t.rows.size() - 1;
  cout << split << ',' << p.tau * p.cooling << ',' << p.cooling << ',' << p.tau
       << ',' << sqrt(base2 / n) << ',' << sqrt(err2 / n) << ',' << outside
       << '\n';
}

// Replay from measured inputs only. Measured voltage is never fed back.
void report(const Model &m, const Trace &t, const string &split, bool detail) {
  double vp = 0, err2 = 0, pErr2 = 0, net = 0, observed = 0, discharge = 0,
         regen = 0;
  size_t outside = 0;
  if (detail)
    cout << "time,ocv,resistance,vp,voltage_pred,power_pred,series_heat_W,in_"
            "range\n";
  for (size_t j = 0; j < t.rows.size(); j++) {
    const auto &x = t.rows[j];
    double e = m.openCircuit(x.soc, x.temp), r = m.resistance(x.soc, x.temp);
    double v = e - x.i * r - vp, p = v * x.i;
    if (!(v > 0 && r > 0 && e > 0 && isfinite(p) && isfinite(r * x.i * x.i)))
      throw runtime_error("nonphysical prediction: check range and units");
    bool supported = m.covers(x.soc, x.temp);
    outside += !supported;
    if (detail)
      cout << x.time << ',' << e << ',' << r << ',' << vp << ',' << v << ','
           << p << ',' << r * x.i * x.i << ',' << supported << '\n';
    if (t.measured) {
      double error = v - x.v;
      err2 += error * error;
      pErr2 += pow(error * x.i, 2);
    }
    if (j + 1 < t.rows.size()) {
      double dt = t.rows[j + 1].time - x.time;
      net += p * dt / 3600;
      discharge += max(p, 0.) * dt / 3600;
      regen += max(-p, 0.) * dt / 3600;
      observed += x.v * x.i * dt / 3600;
      vp = m.polarize(vp, x.i, dt);
    }
  }
  if (outside)
    cerr << "warning: " << split << " extrapolates " << outside
         << " samples outside SOC/temperature bounds\n";
  if (!detail) {
    if (!isfinite(err2 + pErr2) || !isfinite(discharge + regen) ||
        !isfinite(observed))
      throw runtime_error("nonfinite metrics");
    cout << split << ',' << t.rows.size() << ',' << sqrt(err2 / t.rows.size())
         << ',' << sqrt(pErr2 / t.rows.size()) << ',' << observed << ',' << net
         << ',' << discharge << ',' << regen << ',' << outside << '\n';
  }
}
double positive(const string &value) {
  size_t used;
  double x = stod(value, &used);
  if (used != value.size() || !isfinite(x) || x <= 0)
    throw runtime_error("expected positive number");
  return x;
}
} // namespace
int main(int argc, char **argv) try {
  cout << setprecision(12);
  if (argc == 2 && string(argv[1]) == "--help") {
    cout << usage;
    return 0;
  }
  if (argc == 5 && string(argv[1]) == "thermal") {
    auto m = battery::load(argv[2]);
    auto train = readTrace(argv[3], true, true),
         test = readTrace(argv[4], true, true);
    if (filesystem::equivalent(argv[3], argv[4]))
      throw runtime_error("use separate thermal train and test records");
    auto p = fitHeat(m, train);
    cout << "split,capacity_J_K,cooling_W_K,tau_s,initial_hold_rmse_C,thermal_"
            "rmse_C,extrapolated\n";
    reportHeat(m, train, p, "train");
    reportHeat(m, test, p, "test");
    return 0;
  }
  if (argc == 4 && string(argv[1]) == "predict") {
    report(battery::load(argv[2]), readTrace(argv[3], false), "prediction",
           true);
    return 0;
  }
  if (argc < 5 || string(argv[1]) != "fit")
    throw runtime_error(usage);
  Options o;
  vector<string> paths{argv[2]};
  bool bounds = false;
  for (int j = 5; j < argc; j++) {
    string flag = argv[j];
    if (flag == "--rc")
      o.rc = true;
    else if (flag == "--isothermal")
      o.thermal = false;
    else if (flag == "--fixed-resistance")
      o.varying = false;
    else if (flag == "--train" && j + 1 < argc)
      paths.emplace_back(argv[++j]);
    else if ((flag == "--tau-min" || flag == "--tau-max") && j + 1 < argc) {
      bounds = true;
      (flag == "--tau-min" ? o.low : o.high) = positive(argv[++j]);
    } else
      throw runtime_error(usage);
  }
  if (o.low >= o.high || (bounds && !o.rc))
    throw runtime_error("tau bounds must increase and require --rc");
  vector<Trace> train;
  auto test = readTrace(argv[3], true);
  if (filesystem::exists(argv[4]) && filesystem::equivalent(argv[3], argv[4]))
    throw runtime_error("output would overwrite test");
  for (size_t j = 0; j < paths.size(); j++) {
    const auto &path = paths[j];
    auto t = readTrace(path, true);
    for (size_t k = 0; k < j; k++)
      if (filesystem::equivalent(path, paths[k]))
        throw runtime_error("duplicate training trace");
    if (filesystem::equivalent(path, argv[3]))
      throw runtime_error("use separate training and test files");
    if (filesystem::exists(argv[4]) && filesystem::equivalent(path, argv[4]))
      throw runtime_error("output would overwrite training");
    train.push_back(std::move(t));
  }
  auto fitResult = fit(train, o);
  cout << "split,samples,voltage_rmse_V,power_rmse_W,measured_net_Wh,predicted_"
          "net_Wh,discharged_Wh,returned_Wh,extrapolated\n";
  for (size_t j = 0; j < train.size(); j++)
    report(fitResult.model, train[j], "train" + to_string(j + 1), false);
  report(fitResult.model, test, "test", false);
  battery::save(fitResult.model, argv[4]);
  return 0;
} catch (const exception &e) {
  cerr << "battery_id: " << e.what() << '\n';
  return 1;
}
