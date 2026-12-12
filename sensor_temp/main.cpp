// Independent thermal transfer functions for instrumented robot channels.
#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <numeric>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
using namespace std;
constexpr char help[] =
    "sensor_temp_id fit train.csv test.csv profile.csv [--quadratic] "
    "[--lag-grid 0,2,10]\n"
    "sensor_temp_id apply profile.csv raw.csv corrected.csv\n"
    "sensor_temp_id apply-wide profile.csv input.csv output.csv [--no-header] "
    "[--drop probe,extra] column:temperature:channel ...\n"
    "Input header: time,channel,kind,temperature,raw[,reference]. Kinds: "
    "scalar, offset, angle (rad).";
constexpr char schema[] =
    "channel,kind,degree,lag_s,min_c,max_c,b0,b1,b2,k0,k1,k2,c0,c1,c2";
constexpr double pi = 3.14159265358979323846;
struct Sample {
  double t, temp, raw, reference;
  string name;
  string kind;
};
using Log = vector<Sample>;
struct Model {
  string kind;
  int degree{};
  double lag{}, lo{}, hi{};
  // Coefficients in actual degrees C about the midpoint of the fitted range.
  // Scalar: b + k*reference. Angle: reference + b + k*sin(reference) +
  // c*cos(reference).
  array<double, 9> p{};
  double origin() const { return .5 * (hi + lo); }
  double value(int j, double x) const {
    return p[j] + x * (p[j + 1] + x * p[j + 2]);
  }
  void validate() const;
  double correct(double raw, double temp) const;
};

double number(const string &s) {
  size_t n;
  double v = stod(s, &n);
  if (n != s.size() || !isfinite(v))
    throw runtime_error("expected finite number");
  return v;
}
vector<string> split(const string &line, char delimiter = ',') {
  if (line.empty() || line.back() == delimiter)
    throw runtime_error("missing field");
  vector<string> f;
  istringstream in(line);
  for (string a; getline(in, a, delimiter);)
    f.push_back(a);
  return f;
}
string kind(const string &s) {
  if (s != "angle" && s != "scalar" && s != "offset")
    throw runtime_error("expected angle, offset or scalar");
  return s;
}
template <typename Visitor>
void read_csv(const string &path, const string &header, size_t count,
              Visitor visit) {
  ifstream in(path);
  if (!in)
    throw runtime_error("cannot open " + path);
  int line_no = 0;
  for (string line; getline(in, line);) {
    line_no++;
    if (!line.empty() && line.back() == '\r')
      line.pop_back();
    if (line_no == 1) {
      if (line != header)
        throw runtime_error(path + " expected " + header);
      continue;
    }
    try {
      auto f = split(line);
      if (f.size() != count)
        throw runtime_error("wrong column count");
      visit(f);
    } catch (const exception &e) {
      throw runtime_error(path + ":" + to_string(line_no) + " " + e.what());
    }
  }
  if (line_no < 2 || in.bad())
    throw runtime_error("empty or unreadable log: " + path);
}
Log load(const string &path, bool labels) {
  Log data;
  map<string, size_t> last;
  string head = "time,channel,kind,temperature,raw";
  read_csv(
      path, labels ? head + ",reference" : head, labels ? 6 : 5, [&](auto &f) {
        Sample x{number(f[0]), number(f[3]),
                 number(f[4]), labels ? number(f[5]) : 0,
                 f[1],         kind(f[2])};
        if (x.name.empty() || x.name.find_first_of(" \"\t") != string::npos)
          throw runtime_error("invalid channel");
        auto it = last.find(x.name);
        if (it != last.end()) {
          auto &prev = data[it->second];
          if (x.kind != prev.kind || x.t <= prev.t)
            throw runtime_error("channel kind changed or time not increasing");
        }
        last[x.name] = data.size();
        data.push_back(x);
      });
  return data;
}
map<string, Log> group(const Log &data) {
  map<string, Log> out;
  for (auto &s : data)
    out[s.name].push_back(s);
  return out;
}
double wrap(double a) {
  double b = remainder(a, 2 * pi);
  return b >= pi ? b - 2 * pi : b;
}
double diff(double a, const Sample &s) {
  return s.kind == "angle" ? wrap(a - s.reference) : a - s.reference;
}
void Model::validate() const {
  if (lag < 0 || !(lo < hi) || !isfinite(hi - lo) || !isfinite(origin()) ||
      degree < 0 || degree > 2)
    throw runtime_error("invalid thermal profile range");
  for (int j = 0; j < 9; j++)
    if (!isfinite(p[j]) ||
        ((j % 3 > degree || (kind != "angle" && j >= 6)) && p[j] != 0))
      throw runtime_error("invalid thermal coefficient");
  // Check continuous extrema, not just sampled temperatures.
  auto range = [&](int j) {
    double r = (hi - lo) * .5, a = value(j, -r), b = value(j, r);
    if (a > b)
      swap(a, b);
    if (p[j + 2]) {
      double x = -.5 * p[j + 1] / p[j + 2];
      if (abs(x) < r) {
        a = min(a, value(j, x));
        b = max(b, value(j, x));
      }
    }
    if (!isfinite(a) || !isfinite(b))
      throw runtime_error("nonfinite transfer function");
    return pair<double, double>{a, b};
  };
  auto peak = [&](int j) {
    auto v = range(j);
    return max(abs(v.first), abs(v.second));
  };
  if (kind == "offset" && (p[3] != 1 || p[4] || p[5]))
    throw runtime_error("offset requires unit gain");
  if (kind == "angle") {
    double h = hypot(peak(3), peak(6));
    if (h >= .9 || peak(0) + h >= pi)
      throw runtime_error("ambiguous cyclic response");
  } else {
    auto g = range(3);
    if (g.first <= 1e-8 && g.second >= -1e-8)
      throw runtime_error("singular gain over training range");
    peak(0);
  }
}
double Model::correct(double raw, double temp) const {
  double x = clamp(temp, lo, hi) - origin();
  double y = raw - value(0, x), k = value(3, x);
  if (kind != "angle")
    return y / k;
  // The cyclic mapping is monotone, with the inverse inside this bracket.
  y = wrap(y);
  double c = value(6, x), radius = hypot(k, c), left = y - radius,
         right = y + radius;
  for (int i = 0; i < 48; i++) {
    double q = .5 * (left + right);
    if (q + k * sin(q) + c * cos(q) < y)
      left = q;
    else
      right = q;
  }
  return wrap(.5 * (left + right));
}
struct ThermalState {
  double t = 0, temp = 0;
  bool started = false;
  double update(double time, double reading, double lag) {
    if (!started || lag == 0)
      temp = reading;
    else
      temp += (reading - temp) * -expm1(-(time - t) / lag);
    started = true;
    t = time;
    return temp;
  }
};
vector<double> temperatures(const Log &data, double lag) {
  ThermalState state;
  vector<double> out;
  for (auto &s : data)
    out.push_back(state.update(s.t, s.temp, lag));
  return out;
}

// Givens QR on centered/scaled predictors. The final column is the raw
// response. Reject nearly dependent predictors instead of adding priors.
using Row = array<double, 10>;
Row solve(const vector<Row> &rows, int n, const vector<double> &weights) {
  array<Row, 9> r{};
  for (size_t i = 0; i < rows.size(); i++) {
    auto v = rows[i];
    for (int j = 0; j <= n; j++)
      v[j] *= weights[i];
    for (int j = 0; j < n; j++) {
      if (v[j] == 0)
        continue;
      double norm = hypot(v[j], r[j][j]);
      double c = r[j][j] / norm, s = v[j] / norm;
      for (int k = j; k <= n; k++) {
        double old = r[j][k];
        r[j][k] = c * old + s * v[k];
        v[k] = -s * old + c * v[k];
      }
    }
  }
  Row beta{};
  for (int j = n - 1; j >= 0; j--) {
    if (!(r[j][j] > 1e-4 * sqrt(double(rows.size()))))
      throw runtime_error(
          "insufficient independent temperature and reference excitation");
    double y = r[j][n];
    for (int k = j + 1; k < n; k++)
      y -= r[j][k] * beta[k];
    beta[j] = y / r[j][j];
  }
  return beta;
}
Row regression(const vector<Row> &rows, int n) {
  vector<double> weights(rows.size(), 1.), resid(rows.size());
  Row beta{};
  for (int step = 0; step < 20; step++) {
    beta = solve(rows, n, weights);
    for (size_t i = 0; i < rows.size(); i++) {
      auto &r = rows[i];
      resid[i] =
          abs(inner_product(r.begin(), r.begin() + n, beta.begin(), -r[n]));
    }
    auto sorted = resid;
    auto mid = sorted.begin() + sorted.size() / 2;
    nth_element(sorted.begin(), mid, sorted.end());
    double cutoff = max(1e-12, 1.345 * 1.4826 * (*mid)), change = 0;
    for (size_t i = 0; i < weights.size(); i++) {
      double w = sqrt(cutoff / max(cutoff, resid[i]));
      change = max(change, abs(w - weights[i]));
      weights[i] = w;
    }
    if (change < 1e-5)
      break;
  }
  return beta;
}
// Assign entire consecutive blocks to each of four validation folds.
// Filtering uses the input temperature only, never the validation labels.
int fold(size_t i, size_t count) { return int((16 * i / count) % 4); }
Model estimate(const Log &data, const vector<double> &temps, double lag,
               int degree, int omit = -1) {
  Model m;
  m.kind = data.front().kind;
  m.degree = degree;
  m.lag = lag;
  double refLo = numeric_limits<double>::infinity(), refHi = -refLo;
  m.lo = refLo;
  m.hi = refHi;
  for (size_t i = 0; i < data.size(); i++)
    if (fold(i, data.size()) != omit) {
      m.lo = min(m.lo, temps[i]);
      m.hi = max(m.hi, temps[i]);
      refLo = min(refLo, data[i].reference);
      refHi = max(refHi, data[i].reference);
    }
  double span = .5 * (m.hi - m.lo);
  double center = .5 * (refLo + refHi), scale = .5 * (refHi - refLo);
  if (!(span > 0) || (degree && span < 1.5 - 1e-8))
    throw runtime_error("need >=3 deg C temperature span");
  if (m.kind != "offset" && !(scale > 1e-10 * max(1., abs(center))))
    throw runtime_error("vary the reference within each temperature band");
  int width = degree + 1, n = (m.kind == "angle"    ? 3
                               : m.kind == "offset" ? 1
                                                    : 2) *
                              width;
  vector<Row> rows;
  for (size_t i = 0; i < data.size(); i++)
    if (fold(i, data.size()) != omit) {
      const auto &s = data[i];
      double x = s.reference;
      Row r{};
      double dt = (temps[i] - m.origin()) / span;
      double f = 1;
      for (int k = 0; k < width; k++) {
        r[k] = f;
        if (m.kind != "offset")
          r[k + width] =
              f * (m.kind == "angle" ? sin(x) : (x - center) / scale);
        if (m.kind == "angle")
          r[k + 2 * width] = f * cos(x);
        f *= dt;
      }
      r[n] = m.kind != "scalar" ? diff(s.raw, s) : s.raw;
      rows.push_back(r);
    }
  auto fit = regression(rows, n);
  double factor = 1;
  for (int j = 0; j < width; j++) {
    if (m.kind == "offset")
      m.p[3] = 1.;
    else
      m.p[3 + j] = fit[width + j] * factor / (m.kind == "angle" ? 1 : scale);
    m.p[j] = fit[j] * factor - (m.kind != "scalar" ? 0 : center * m.p[3 + j]);
    if (m.kind == "angle")
      m.p[6 + j] = fit[2 * width + j] * factor;
    factor /= span;
  }
  m.validate();
  return m;
}
struct Candidate {
  Model model;
  double mae;
};
Candidate validate(const Log &data, double lag, int degree) {
  auto temps = temperatures(data, lag);
  double sum = 0;
  for (int f = 0; f < 4; f++) {
    auto m = estimate(data, temps, lag, degree, f);
    for (size_t i = 0; i < data.size(); i++)
      if (fold(i, data.size()) == f)
        sum += abs(diff(m.correct(data[i].raw, temps[i]), data[i]));
  }
  if (!isfinite(sum))
    throw runtime_error("nonfinite validation metric");
  return {estimate(data, temps, lag, degree), sum / data.size()};
}
string modelRow(const string &name, const Model &m) {
  ostringstream out;
  out << setprecision(17) << name << ',' << m.kind << ',' << m.degree << ','
      << m.lag << ',' << m.lo << ',' << m.hi;
  for (auto b : m.p)
    out << ',' << b;
  return out.str();
}
Model parseModel(const vector<string> &f) {
  Model m;
  m.kind = kind(f[1]);
  double degree = number(f[2]);
  if (degree < 0 || degree > 2 || floor(degree) != degree)
    throw runtime_error("bad degree");
  m.degree = int(degree);
  m.lag = number(f[3]);
  m.lo = number(f[4]);
  m.hi = number(f[5]);
  for (int j = 0; j < 9; j++)
    m.p[j] = number(f[6 + j]);
  m.validate();
  return m;
}
void warn(const string &name, size_t count) {
  if (count)
    cerr << name << ": " << count
         << " effective temperatures outside calibration range, clamped to "
            "nearest endpoint\n";
}
void write(const string &path, const string &content) {
  ofstream out(path);
  out.exceptions(ios::badbit | ios::failbit);
  out << content;
  out.close();
}

void fitAll(const string &profile, const map<string, Log> &train,
            const map<string, Log> &test, const set<double> &lags, int degree) {
  if (train.size() != test.size())
    throw runtime_error("channel lists must match");
  ostringstream models, metrics;
  models << schema << '\n';
  metrics << setprecision(12)
          << "channel,degree,lag_s,cv_fixed_mae,cv_selected_mae,test_raw_rmse,"
             "test_fixed_rmse,test_selected_rmse,test_clamped,test_count\n";
  for (auto &[name, data] : train) {
    if (!test.count(name) || test.at(name).front().kind != data.front().kind)
      throw runtime_error("test missing matching channel " + name);
    if (data.size() < 40)
      throw runtime_error(name + ": need at least 40 training samples");
    auto base = validate(data, 0, 0), best = base;
    bool valid = false;
    for (int d = 1; d <= degree; d++)
      for (double lag : lags) {
        if (lag > (data.back().t - data.front().t) / 4)
          continue;
        try {
          auto current = validate(data, lag, d);
          valid = true;
          if (current.mae + 1e-12 < .95 * best.mae)
            best = current;
        } catch (const runtime_error &e) {
          cerr << name << ": skipping degree " << d << " lag " << lag << ": "
               << e.what() << '\n';
        }
      }
    if (!valid)
      throw runtime_error(name +
                          ": no identifiable thermal model; repeat independent "
                          "reference levels across more temperatures");
    auto &m = best.model;
    models << modelRow(name, m) << '\n';
    double raw = 0, fixed = 0, selected = 0;
    size_t clamped = 0;
    ThermalState state;
    for (auto &s : test.at(name)) {
      double t = state.update(s.t, s.temp, m.lag);
      clamped += t < m.lo || t > m.hi;
      raw = hypot(raw, diff(s.raw, s));
      fixed = hypot(fixed, diff(base.model.correct(s.raw, s.temp), s));
      selected = hypot(selected, diff(m.correct(s.raw, t), s));
    }
    if (!isfinite(raw + fixed + selected))
      throw runtime_error("nonfinite test metrics");
    warn(name, clamped);
    if (selected > fixed)
      cerr << name << ": selected correction worsened held-out RMSE\n";
    double n = sqrt(double(test.at(name).size()));
    metrics << name << ',' << m.degree << ',' << m.lag << ',' << base.mae << ','
            << best.mae << ',' << raw / n << ',' << fixed / n << ','
            << selected / n << ',' << clamped << ',' << test.at(name).size()
            << '\n';
  }
  write(profile, models.str());
  cout << metrics.str();
}
map<string, Model> readModels(const string &profile) {
  map<string, Model> models;
  read_csv(profile, schema, 15, [&](auto &f) {
    if (f[0].empty() || !models.emplace(f[0], parseModel(f)).second)
      throw runtime_error("duplicate or missing channel");
  });
  return models;
}
void applyProfile(const string &profile, const string &path,
                  const string &output) {
  auto models = readModels(profile);
  map<string, ThermalState> state;
  map<string, size_t> outside;
  ostringstream out;
  out << setprecision(17)
      << "time,channel,kind,temperature,raw,corrected,effective_c,clamped\n";
  for (auto &s : load(path, false)) {
    if (!models.count(s.name) || models.at(s.name).kind != s.kind)
      throw runtime_error("unknown channel or kind " + s.name);
    auto &m = models.at(s.name);
    double t = state[s.name].update(s.t, s.temp, m.lag);
    bool clamped = t < m.lo || t > m.hi;
    outside[s.name] += clamped;
    double y = m.correct(s.raw, t);
    if (!isfinite(y) || !isfinite(t))
      throw runtime_error("nonfinite output");
    out << s.t << ',' << s.name << ',' << s.kind << ',' << s.temp << ','
        << s.raw << ',' << y << ',' << t << ',' << clamped << '\n';
  }
  for (auto &[name, n] : outside)
    warn(name, n);
  write(output, out.str());
}

// Preserve the existing column order so calibrated data can be passed
// directly to imu_id, motor_id, battery_id, or the headerless sysid reader.
void applyWide(const string &profile, const string &input, const string &output,
               const vector<string> &options) {
  auto models = readModels(profile);
  bool header = true;
  vector<vector<string>> mappings;
  set<string> drop;
  for (size_t i = 0; i < options.size(); i++) {
    if (options[i] == "--no-header") {
      header = false;
      continue;
    }
    if (options[i] == "--drop" && i + 1 < options.size()) {
      for (auto &s : split(options[++i]))
        drop.insert(s);
      continue;
    }
    auto fields = split(options[i], ':');
    if (fields.size() != 3 || !models.count(fields[2]))
      throw runtime_error(
          "expected value:temperature:channel with known profile channel");
    mappings.push_back(fields);
  }
  if (mappings.empty())
    throw runtime_error("no channels specified");
  ifstream in(input);
  string line;
  if (!getline(in, line))
    throw runtime_error("empty wide CSV");
  if (!line.empty() && line.back() == '\r')
    line.pop_back();
  auto names = split(line);
  if (!header)
    for (size_t i = 0; i < names.size(); i++)
      names[i] = to_string(i);
  if (header && names[0] != "time")
    throw runtime_error("time must be the first column");
  map<string, size_t> cols;
  for (size_t i = 0; i < names.size(); i++)
    if (names[i].empty() || !cols.emplace(names[i], i).second)
      throw runtime_error("duplicate or missing column name");
  auto column = [&](const string &name) {
    if (!cols.count(name))
      throw runtime_error("missing column " + name);
    return cols.at(name);
  };
  for (auto &name : drop)
    if (!column(name))
      throw runtime_error("cannot drop time");
  struct Mapping {
    size_t temperature;
    Model model;
    ThermalState state;
    size_t outside = 0;
  };
  map<size_t, Mapping> transforms;
  for (auto &f : mappings) {
    size_t value = column(f[0]), probe = column(f[1]);
    if (!value || !probe || probe == value || drop.count(f[0]) ||
        !transforms.emplace(value, Mapping{probe, models.at(f[2]), {}, 0})
             .second)
      throw runtime_error("invalid or duplicate value/temperature mapping");
  }
  for (auto &[i, t] : transforms)
    if (transforms.count(t.temperature))
      throw runtime_error("use a separate probe, not a column being corrected");
  ostringstream out;
  out << setprecision(17);
  if (header) {
    for (size_t i = 0; i < names.size(); i++)
      if (!drop.count(names[i]))
        out << (i ? "," : "") << names[i];
    out << '\n';
  }
  double last = -numeric_limits<double>::infinity();
  bool haveRow = false;
  bool first = true;
  while ((first && !header) || getline(in, line)) {
    first = false;
    if (!line.empty() && line.back() == '\r')
      line.pop_back();
    auto fields = split(line);
    if (fields.size() != names.size())
      throw runtime_error("wrong wide CSV column count");
    double t = number(fields.front());
    if (t <= last)
      throw runtime_error("wide CSV times must strictly increase");
    last = t;
    haveRow = true;
    for (size_t i = 0; i < names.size(); i++) {
      if (drop.count(names[i]))
        continue;
      if (i)
        out << ',';
      if (!transforms.count(i)) {
        out << fields[i];
        continue;
      }
      auto &x = transforms.at(i);
      auto &m = x.model;
      auto temp = x.state.update(t, number(fields[x.temperature]), m.lag);
      x.outside += temp < m.lo || temp > m.hi;
      if (fields[i] == "?") {
        out << "?";
        continue;
      }
      double corrected = m.correct(number(fields[i]), temp);
      if (!isfinite(corrected))
        throw runtime_error("nonfinite corrected value");
      out << corrected;
    }
    out << '\n';
  }
  if (!haveRow || in.bad())
    throw runtime_error("cannot read wide CSV");
  for (auto &[i, x] : transforms)
    warn(names[i], x.outside);
  write(output, out.str());
}
} // namespace

int main(int argc, char **argv) try {
  if (argc == 2 && string(argv[1]) == "--help") {
    cout << help << '\n';
    return 0;
  }
  if (argc < 5)
    throw runtime_error(help);
  string cmd = argv[1];
  if (filesystem::exists(argv[4]) &&
      (filesystem::equivalent(argv[2], argv[4]) ||
       filesystem::equivalent(argv[3], argv[4])))
    throw runtime_error("output would overwrite input");
  if (cmd == "apply-wide") {
    applyWide(argv[2], argv[3], argv[4], vector<string>(argv + 5, argv + argc));
    return 0;
  }
  if (cmd == "apply" && argc == 5) {
    applyProfile(argv[2], argv[3], argv[4]);
    return 0;
  }
  if (cmd != "fit")
    throw runtime_error(help);
  if (filesystem::equivalent(argv[2], argv[3]))
    throw runtime_error("provide separate train and test files");
  set<double> lags{0};
  int degree = 1;
  for (int i = 5; i < argc; i++) {
    string a = argv[i];
    if (a == "--quadratic")
      degree = 2;
    else if (a == "--lag-grid" && ++i < argc)
      for (auto &field : split(argv[i])) {
        double tau = number(field);
        if (tau < 0)
          throw runtime_error("negative lag");
        lags.insert(tau);
      }
    else
      throw runtime_error(help);
  }
  fitAll(argv[4], group(load(argv[2], true)), group(load(argv[3], true)), lags,
         degree);
  return 0;
} catch (const exception &e) {
  cerr << "sensor_temp_id: " << e.what() << '\n';
  return 1;
}
