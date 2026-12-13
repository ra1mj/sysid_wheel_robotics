// Estimate aggregate net battery energy from ordinary controller logs.
// The feature coefficients are empirical and cannot identify individual motors.
#include "../common/csv.hpp"
#include "../common/qr.hpp"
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
using namespace std;
constexpr int cols = 5;
using X = array<double, cols>;
using Fields = vector<string>;
enum class Meter { None, Wh, Ah, VI };
struct Format {
  int n;
  bool command, current, temperature;
  Fields names() const {
    Fields names{"time"};
    for (int j = 0; j < n; j++) {
      string i = to_string(j);
      if (command)
        names.push_back("u" + i);
      names.push_back("w" + i);
      if (current)
        names.push_back("iq" + i);
      if (temperature)
        names.push_back("temp" + i);
    }
    return names;
  }
};
struct Row {
  double time;
  X x;
  bool metered;
  double counter, voltage, current;
};
struct Data {
  Format format;
  Meter meter;
  vector<Row> rows;
};
struct Window {
  X x;
  double seconds, watts;
};
using Blocks = vector<Window>;

Fields split(const string &line) {
  Fields f;
  istringstream in(line);
  for (string item; getline(in, item, ',');)
    f.push_back(item);
  if (!line.empty() && line.back() == ',')
    f.emplace_back();
  return f;
}
string getLine(istream &in) {
  string s;
  if (!getline(in, s))
    throw runtime_error("missing header or profile data");
  if (!s.empty() && s.back() == '\r')
    s.pop_back();
  return s;
}
using csv::number;
Format parse(const Fields &names) {
  for (auto f : vector<Format>{{1, true, false, false},
                               {1, true, true, false},
                               {1, true, true, true},
                               {1, false, true, false},
                               {1, false, true, true}}) {
    size_t stride = f.names().size() - 1;
    if (names.size() <= stride || (names.size() - 1) % stride)
      continue;
    f.n = (names.size() - 1) / stride;
    if (f.names() == names)
      return f;
  }
  throw runtime_error("expected time,u0,w0,... or time,[u0,]w0,iq0[,temp0],... "
                      "with sequential indices");
}
bool valid(const X &x) {
  return all_of(x.begin(), x.end(), [](double a) { return isfinite(a); });
}
Data load(const string &file, bool labels) {
  ifstream input(file);
  if (!input)
    throw runtime_error("cannot open " + file);
  auto header = split(getLine(input));
  const auto width = header.size();
  Meter meter = Meter::None;
  if (labels) {
    if (width >= 2 && header.back() == "wh") {
      header.pop_back();
      meter = Meter::Wh;
    } else if (width >= 3 && header[width - 2] == "ah" &&
               header.back() == "voltage") {
      header.resize(width - 2);
      meter = Meter::Ah;
    } else if (width >= 3 && header[width - 2] == "voltage" &&
               header.back() == "current") {
      header.resize(width - 2);
      meter = Meter::VI;
    } else
      throw runtime_error("need wh, ah,voltage or voltage,current at the "
                          "end of each log header");
  }
  auto f = parse(header);
  Data log{f, meter, {}};
  for (string line; getline(input, line);) {
    try {
      if (!line.empty() && line.back() == '\r')
        line.pop_back();
      csv::Row fields{line};
      Row row{};
      row.time = fields.number();
      if (!log.rows.empty() && row.time <= log.rows.back().time)
        throw runtime_error("time must increase");
      row.x[0] = 1;
      for (int k = 0; k < f.n; k++) {
        double u = f.command ? fields.number() : 0;
        double w = fields.number();
        double s = f.current ? fields.number() : u;
        double delta = f.temperature ? fields.number() - 25. : 0;
        if (f.temperature && delta <= -298.15)
          throw runtime_error("temperature below absolute zero");
        double sw = s * w;
        row.x[1] += s * s;
        row.x[2] += f.current ? sw : abs(w);
        row.x[3] += f.current ? min(sw, 0.) : sw;
        row.x[4] += f.current ? s * s * delta : min(sw, 0.);
      }
      if (!valid(row.x))
        throw runtime_error("feature overflow");
      if (labels) {
        double first = fields.number(true);
        row.metered = isfinite(first);
        if (meter == Meter::Wh)
          row.counter = first;
        else {
          double second = fields.number(true);
          if (row.metered != isfinite(second))
            throw runtime_error("mark both missing BMS columns with ?");
          if (meter == Meter::Ah) {
            row.counter = first;
            row.voltage = second;
          } else {
            row.voltage = first;
            row.current = second;
          }
          if (row.voltage <= 0)
            throw runtime_error("voltage must be positive");
        }
      }
      fields.finish();
      log.rows.push_back(row);
    } catch (const exception &e) {
      throw runtime_error(file + ":" + to_string(log.rows.size() + 2) + " " +
                          e.what());
    }
  }
  if (input.bad() || log.rows.size() < 2)
    throw runtime_error("empty, short or unreadable log: " + file);
  if (labels && (!log.rows.front().metered || !log.rows.back().metered))
    throw runtime_error("trim log to first and last BMS sample");
  return log;
}

// Integrate features at robot rate and labels at BMS rate. Windows always
// end at a true BMS observation, never at an interpolated counter value.
Blocks aggregate(const Data &log, double window, bool training) {
  auto &rows = log.rows;
  Blocks blocks;
  size_t last = 0, start = 0, updates = 0;
  double energy = 0, maxGap = 0;
  X integral{};
  for (size_t i = 1; i < rows.size(); i++) {
    const auto &r = rows[i];
    auto &a = rows[last];
    const double dt = r.time - rows[i - 1].time;
    for (int j = 0; j < cols; j++)
      integral[j] += dt * rows[i - 1].x[j];
    if (!r.metered)
      continue;
    double gap = r.time - a.time;
    maxGap = max(maxGap, gap);
    if (log.meter == Meter::VI)
      energy += a.voltage * a.current * gap;
    else {
      double diff = r.counter - a.counter;
      if (diff != 0)
        updates++;
      energy += 3600 * diff *
                (log.meter == Meter::Ah ? .5 * (r.voltage + a.voltage) : 1.);
    }
    last = i;
    double span = r.time - rows[start].time;
    if (i + 1 < rows.size() &&
        (span < window - 1e-9 || rows.back().time - r.time < .5 * window))
      continue;
    for (auto &v : integral)
      v /= span;
    if (!valid(integral) || !isfinite(energy) || !isfinite(span) ||
        !isfinite(energy / span))
      throw runtime_error("non-finite window");
    blocks.push_back({integral, span, energy / span});
    integral.fill(0);
    energy = 0;
    start = i;
  }
  if (maxGap > window)
    cerr << "warning: some BMS samples are farther apart than --window\n";
  if (training && blocks.size() < 12)
    throw runtime_error("need >=12 training windows; increase recording "
                        "duration or reduce --window");
  if (training && log.meter != Meter::VI && updates < 8)
    throw runtime_error("too few changes in cumulative energy; use longer "
                        "recordings or finer counters");
  if (training && log.meter != Meter::VI && updates < 2 * blocks.size())
    cerr << "warning: coarse counter, consider longer windows\n";
  return blocks;
}
double dot(const X &a, const X &b) {
  return inner_product(a.begin(), a.end(), b.begin(), 0.);
}
double meanW(const Blocks &blocks) {
  double t = 0, e = 0;
  for (auto &b : blocks) {
    t += b.seconds;
    e += b.watts * b.seconds;
  }
  return e / t;
}
struct Insufficient : runtime_error {
  Insufficient()
      : runtime_error("unidentifiable features; vary commands, speed, "
                      "acceleration and load") {}
};

// Duration-weighted linear fit by Givens QR after column normalization.
X regress(const Blocks &b, int mask) {
  X norm{};
  for (auto &w : b)
    for (int j = 0; j < cols; ++j)
      norm[j] = hypot(norm[j], sqrt(w.seconds) * w.x[j]);
  for (int j = 0; j < cols; ++j)
    if ((mask >> j & 1) && (!(norm[j] > 1e-12) || !isfinite(norm[j])))
      throw Insufficient();
  // Pack the active columns in increasing order, including sparse mask 23.
  int n = 0;
  array<int, cols> active{};
  for (int j = 0; j < cols; j++)
    if (mask >> j & 1)
      active[n++] = j;
  lsq::QR<cols> qr(n);
  for (auto &w : b) {
    lsq::QR<cols>::Row row{};
    double scale = sqrt(w.seconds);
    for (int k = 0; k < n; k++) {
      int j = active[k];
      row[k] = scale * w.x[j] / norm[j];
    }
    row.back() = scale * w.watts;
    qr.add(row);
  }
  auto solution = qr.solve(0., 1e-4, Insufficient());
  X beta{};
  for (int k = 0; k < n; k++)
    beta[active[k]] = solution[k] / norm[active[k]];
  if (!valid(beta))
    throw Insufficient();
  return beta;
}
struct Model {
  Format f;
  X beta, low, high;
  int mask;
};
Model train(const Data &log, const Blocks &b) {
  Model model{log.format, {}, b.front().x, b.front().x, 0};
  double smallest = b.front().watts, largest = smallest;
  for (auto &w : b) {
    smallest = min(smallest, w.watts);
    largest = max(largest, w.watts);
    for (int j = 0; j < cols; j++) {
      model.low[j] = min(model.low[j], w.x[j]);
      model.high[j] = max(model.high[j], w.x[j]);
    }
  }
  if (largest - smallest < 1e-8)
    throw runtime_error("training power has no variation");
  double best = INFINITY;
  for (int mask : {7, 15, 23, 31}) {
    if ((mask & 16) && log.format.current && !log.format.temperature)
      continue;
    try {
      double loss = 0;
      for (size_t fold = 0; fold < 4; fold++) {
        auto begin = fold * b.size() / 4, end = (fold + 1) * b.size() / 4;
        Blocks subset;
        for (size_t i = 0; i < b.size(); i++)
          if (i < begin || i >= end)
            subset.push_back(b[i]);
        X beta = regress(subset, mask);
        for (size_t i = begin; i < end; i++)
          loss += b[i].seconds * abs(dot(beta, b[i].x) - b[i].watts);
      }
      if (loss + 1e-10 < .97 * best) {
        model.beta = regress(b, mask);
        model.mask = mask;
        best = loss;
      }
    } catch (const Insufficient &) {
      continue;
    }
  }
  if (!model.mask)
    throw Insufficient();
  return model;
}
void save(const Model &m, const string &path) {
  ofstream out(path);
  out.exceptions(ios::failbit | ios::badbit);
  out << setprecision(17) << "onboard_energy_v1," << m.mask << "\n";
  bool first = true;
  for (auto &name : m.f.names()) {
    if (!first)
      out << ',';
    out << name;
    first = false;
  }
  out << "\nfeature,coefficient,window_min,window_max\n";
  for (int j = 0; j < cols; j++)
    out << j << ',' << m.beta[j] << ',' << m.low[j] << ',' << m.high[j] << '\n';
  out.close();
}
Model readModel(const string &path) {
  ifstream f(path);
  auto head = split(getLine(f));
  if (head.size() != 2 || head[0] != "onboard_energy_v1")
    throw runtime_error("bad profile header");
  double mask = number(head[1]);
  if (mask != 7 && mask != 15 && mask != 23 && mask != 31)
    throw runtime_error("invalid model mask");
  Model m{parse(split(getLine(f))), {}, {}, {}, int(mask)};
  if ((m.mask & 16) && m.f.current && !m.f.temperature)
    throw runtime_error("temperature selected without a temperature signal");
  if (getLine(f) != "feature,coefficient,window_min,window_max")
    throw runtime_error("invalid profile columns");
  for (int j = 0; j < cols; j++) {
    auto r = split(getLine(f));
    if (r.size() != 4 || number(r[0]) != j)
      throw runtime_error("invalid profile");
    m.beta[j] = number(r[1]);
    m.low[j] = number(r[2]);
    m.high[j] = number(r[3]);
    if (m.low[j] > m.high[j] || (!(m.mask >> j & 1) && m.beta[j] != 0))
      throw runtime_error("invalid profile feature");
  }
  string extra;
  if (f >> extra || f.bad())
    throw runtime_error("unexpected profile data");
  return m;
}
struct Report {
  double seconds = 0, measured = 0, estimated = 0, baseline = 0, rms = 0,
         flatRms = 0;
  int outside = 0;
};
Report report(const Blocks &blocks, const Model &m, double flat) {
  Report r;
  for (auto &b : blocks) {
    r.seconds += b.seconds;
    double pred = dot(m.beta, b.x);
    r.measured += b.seconds * b.watts / 3600;
    r.estimated += b.seconds * pred / 3600;
    r.baseline += b.seconds * flat / 3600;
    r.rms += b.seconds * pow(pred - b.watts, 2);
    r.flatRms += b.seconds * pow(flat - b.watts, 2);
    for (int j = 1; j < cols; j++)
      if ((m.mask >> j & 1) && (b.x[j] < m.low[j] || b.x[j] > m.high[j])) {
        r.outside++;
        break;
      }
  }
  r.rms = sqrt(r.rms / r.seconds);
  r.flatRms = sqrt(r.flatRms / r.seconds);
  for (double x : {r.measured, r.estimated, r.baseline, r.rms, r.flatRms})
    if (!isfinite(x))
      throw runtime_error("nonfinite model output");
  return r;
}
constexpr const char *reportHeader =
    "split,windows,seconds,measured_net_Wh,baseline_net_Wh,estimated_net_Wh,"
    "baseline_window_rmse_W,window_rmse_W,extrapolated_windows\n";
void print(const string &label, const Report &r, size_t n) {
  cout << label << ',' << n << ',' << r.seconds << ',' << r.measured << ','
       << r.baseline << ',' << r.estimated << ',' << r.flatRms << ',' << r.rms
       << ',' << r.outside << '\n';
}
void predict(const Data &log, const Model &m) {
  cout << "time,model_W,estimated_net_Wh\n";
  double energy = 0, previous = 0, t = log.rows.front().time;
  for (auto &row : log.rows) {
    double power = dot(m.beta, row.x);
    energy += previous * (row.time - t) / 3600;
    if (!isfinite(energy) || !isfinite(power))
      throw runtime_error("nonfinite prediction");
    cout << row.time << ',' << power << ',' << energy << '\n';
    t = row.time;
    previous = power;
  }
}
} // namespace
int main(int argc, char **argv) try {
  cout << setprecision(14);
  string mode = argc > 1 ? argv[1] : "";
  int required = mode == "fit" ? 5 : 4;
  bool hasWindow = argc == required + 2 && string(argv[required]) == "--window";
  if ((mode != "fit" && mode != "predict" && mode != "evaluate") ||
      (argc != required && (!hasWindow || mode == "predict")))
    throw runtime_error(
        "usage: onboard_energy_id fit train.csv test.csv profile.csv [--window "
        "seconds] or predict profile.csv inputs.csv or evaluate profile.csv "
        "test.csv [--window seconds]\n"
        "evaluate uses the test mean for baseline columns only");
  double window = hasWindow ? number(argv[required + 1]) : 5;
  if (!(window > 0))
    throw runtime_error("window must be positive");
  if (mode != "fit") {
    auto model = readModel(argv[2]);
    auto data = load(argv[3], mode == "evaluate");
    if (model.f.names() != data.format.names())
      throw runtime_error("signals differ from training");
    if (mode == "predict") {
      predict(data, model);
      return 0;
    }
    auto blocks = aggregate(data, window, false);
    // The v1 profile does not retain the training mean. Only the baseline
    // columns are descriptive statistics of the new metered log.
    auto test = report(blocks, model, meanW(blocks));
    cout << reportHeader;
    print("test", test, blocks.size());
    return 0;
  }
  auto a = load(argv[2], true), b = load(argv[3], true);
  if (filesystem::equivalent(argv[2], argv[3]))
    throw runtime_error("use separate train and test files");
  if (filesystem::exists(argv[4]) &&
      (filesystem::equivalent(argv[2], argv[4]) ||
       filesystem::equivalent(argv[3], argv[4])))
    throw runtime_error("profile would overwrite input");
  if (a.format.names() != b.format.names())
    throw runtime_error("signals differ from training");
  auto trainBlocks = aggregate(a, window, true),
       testBlocks = aggregate(b, window, false);
  auto model = train(a, trainBlocks);
  double baseline = meanW(trainBlocks);
  auto training = report(trainBlocks, model, baseline),
       test = report(testBlocks, model, baseline);
  save(model, argv[4]);
  cout << reportHeader;
  print("train", training, trainBlocks.size());
  print("test", test, testBlocks.size());
  cerr << "active feature mask " << model.mask << "\n";
  if (test.outside)
    cerr << "warning: test windows outside training feature range\n";
  if (abs(test.estimated - test.measured) >= abs(test.baseline - test.measured))
    cerr << "warning: no improvement over fixed power in net test energy\n";
  if (test.rms >= test.flatRms)
    cerr << "warning: no improvement over fixed power on test\n";
  return 0;
} catch (const exception &e) {
  cerr << "onboard_energy_id: " << e.what() << '\n';
  return 1;
}
