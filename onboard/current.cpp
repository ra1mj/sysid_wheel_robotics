// Fit the reported load in its native units. Never turn an estimate into
// measured Iq.
#include "../torque/regression.hpp"
#include "log.hpp"
#include <iomanip>
#include <sstream>
using namespace std;
namespace {
using Row = regression::Row<8>;
using Fit = regression::Fit<8>;
using Rows = vector<Row>;
using onboard::Log;
struct Settings {
  string signal = "iq:";
  int window = 20;
  double minSpeed = .06;
};
struct Sample {
  double time, angle, current, temp;
};

// Tapered weak form: accumulate differences over a whole block instead
// of using noisy instantaneous acceleration as an independent observation.
Rows blocks(const Log &log, const string &axis, const Settings &cfg, double ref,
            bool useTemp) {
  vector<Sample> x;
  x.reserve(log.rows.size());
  const string angle = "q:" + axis, signal = cfg.signal + axis,
               temp = "temp:" + axis;
  for (size_t i = 0; i < log.rows.size(); i++) {
    x.push_back({log.at(i, "time"), log.at(i, angle), log.at(i, signal),
                 useTemp ? log.at(i, temp) : ref});
  }
  Rows rows;
  int n = cfg.window;
  for (size_t i = 0; i + n < x.size(); i += n) {
    double avgDt = (x[i + n].time - x[i].time) / n;
    double dir = copysign(1., x[i + n].angle - x[i].angle);
    bool moving = true;
    // Reject reversals and stiction, tolerating repeated encoder ticks.
    for (int j = 0; j < 4; j++) {
      auto &a = x[i + j * n / 4], &b = x[i + (j + 1) * n / 4];
      if (dir * (b.angle - a.angle) < cfg.minSpeed * (b.time - a.time))
        moving = false;
    }
    for (int j = 0; j < n; j++)
      if (abs(x[i + j + 1].time - x[i + j].time - avgDt) > .25 * avgDt)
        throw runtime_error("gap or large jitter in encoder log");
    if (!moving)
      continue;
    Row row{};
    double sum = 0;
    for (int j = 1; j < n; j++) {
      auto &prev = x[i + j - 1], &s = x[i + j], &next = x[i + j + 1];
      double l = s.time - prev.time, r = next.time - s.time;
      double v0 = (s.angle - prev.angle) / l, v1 = (next.angle - s.angle) / r;
      double phase = (s.time - x[i].time) / (x[i + n].time - x[i].time);
      double w = pow(phase * (1 - phase), 2) * (l + r) * .5;
      double feature[] = {(v1 - v0) * 2 / (l + r), (v0 * r + v1 * l) / (l + r),
                          dir, 1.};
      for (int k = 0; k < 4; k++) {
        row[k] += w * feature[k];
        row[k + 4] += w * feature[k] * (s.temp - ref);
      }
      row[8] += w * s.current;
      sum += w;
    }
    for (double &v : row)
      v /= sum;
    rows.push_back(row);
  }
  if (rows.empty())
    throw runtime_error(axis + ": no moving windows, vary speed and direction");
  return rows;
}

Fit fit(const Rows &rows, int p) {
  if (rows.size() < size_t(2 * p))
    throw runtime_error("too few independent moving windows");
  auto result = regression::estimate<8>(rows, p, 1, true);
  if (result.condition > 1e4)
    throw runtime_error(
        "poor excitation, collect bidirectional runs at different speeds");
  return result;
}
double score(const Rows &rows, const Fit &model) {
  double sum = 0;
  for (auto &row : rows)
    sum = hypot(sum, regression::error<8>(row, model.beta));
  if (!isfinite(sum))
    throw runtime_error("non-finite score");
  return sum / sqrt(rows.size());
}
size_t outsideRange(const Log &log, const string &sensor, double lo, double hi) {
  size_t count = 0;
  for (size_t i = 0; i < log.rows.size(); i++) {
    double t = log.at(i, sensor);
    count += t < lo || t > hi;
  }
  return count;
}
bool physical(const Fit &model, double lo, double hi) {
  auto &p = model.beta;
  for (double d : {lo, hi})
    if (p[0] + p[4] * d <= 0 || p[1] + p[5] * d < 0 || p[2] + p[6] * d < 0)
      return false;
  return true;
}
// The holdout is not consulted when selecting thermal terms.
bool preferThermal(const Rows &rows) {
  double fixed = 0, thermal = 0;
  for (size_t fold = 0; fold < 4; fold++) {
    Rows train, validation;
    for (size_t i = 0; i < rows.size(); i++)
      ((i * 16 / rows.size()) % 4 == fold ? validation : train)
          .push_back(rows[i]);
    auto simple = fit(train, 4), extended = fit(train, 8);
    for (auto &obs : validation) {
      fixed += abs(regression::error<8>(obs, simple.beta));
      thermal += abs(regression::error<8>(obs, extended.beta));
    }
  }
  return fixed > 1e-8 && thermal < .95 * fixed;
}
void identify(const Log &train, const Log &test, const string &axis,
              const Settings &cfg, ostream &out) {
  bool forward = false, reverse = false;
  for (size_t i = 0; i < train.rows.size(); i++) {
    double iq = train.at(i, cfg.signal + axis);
    forward |= iq > 0;
    reverse |= iq < 0;
  }
  if (!forward || !reverse)
    throw runtime_error(axis + ": need both signs of the feedback signal");
  string sensor = "temp:" + axis;
  bool withTemp = train.has(sensor);
  double lo = 0, hi = 0;
  if (withTemp) {
    lo = hi = train.at(0, sensor);
    for (size_t i = 0; i < train.rows.size(); i++) {
      double t = train.at(i, sensor);
      lo = min(t, lo);
      hi = max(t, hi);
    }
  }
  double ref = (hi + lo) / 2;
  auto tr = blocks(train, axis, cfg, ref, withTemp);
  auto fixed = fit(tr, 4), chosen = fixed;
  bool thermal = false;
  string reason = withTemp ? "limited_span" : "no_temp";
  if (hi - lo >= 3) {
    try {
      auto candidate = fit(tr, 8);
      if (!physical(candidate, lo - ref, hi - ref))
        reason = "nonphysical";
      else if (!preferThermal(tr))
        reason = "no_cv_gain";
      else {
        thermal = true;
        chosen = candidate;
        reason = "thermal";
      }
    } catch (const runtime_error &) {
      reason = "insufficient_excitation";
    }
  }
  auto te = blocks(test, axis, cfg, ref, thermal);
  size_t outside = thermal ? outsideRange(test, sensor, lo, hi) : 0;
  // The constant term predicts the mean observed on moving training windows.
  Fit baseline{};
  for (auto &row : tr)
    baseline.beta[3] += row[8] / tr.size();
  bool valid = physical(chosen, lo - ref, hi - ref);
  if (!valid)
    cerr << "warning: " << axis
         << " nonphysical estimate, check feedback sign, units, timing and "
            "loads\n";
  if (outside)
    cerr << "warning: " << axis
         << " extrapolating beyond training temperatures\n";
  out << axis << ',' << reason << ',' << valid << ',' << tr.size() << ','
      << te.size() << ',' << score(tr, chosen) << ',' << score(te, fixed) << ','
      << score(te, chosen) << ',';
  if (withTemp)
    out << ref;
  out << ',' << outside;
  for (int j = 0; j < 8; j++)
    out << ',' << chosen.beta[j];
  out << ',' << score(te, baseline) << ',';
  if (withTemp)
    out << lo << ',' << hi;
  else
    out << ',';
  out << ',' << cfg.signal.substr(0, cfg.signal.size() - 1) << ',' << cfg.window
      << ',' << cfg.minSpeed << '\n';
}

// Replay an immutable fit on the same validation windows as its challenger.
void evaluate(const string &path, const string &header, const Log &test,
              const Settings &cfg, ostream &out) {
  ifstream input(path);
  string line;
  auto readLine = [&] {
    if (!getline(input, line))
      throw runtime_error("missing model or axis in " + path);
    if (!line.empty() && line.back() == '\r')
      line.pop_back();
  };
  readLine();
  if (line != header)
    throw runtime_error("unexpected model header or units");
  auto axes = test.axes(cfg.signal);
  if (axes.empty())
    throw runtime_error("missing validation feedback");
  for (auto &axis : axes) {
    readLine();
    csv::Row r{line};
    if (r.next() != axis)
      throw runtime_error("model axes do not match validation");
    auto selection = r.next();
    bool thermal = selection == "thermal";
    bool withTemp = selection != "no_temp";
    if (!thermal && withTemp && selection != "limited_span" &&
        selection != "no_cv_gain" && selection != "nonphysical" &&
        selection != "insufficient_excitation")
      throw runtime_error("unknown model selection");
    if (r.number() != 1)
      throw runtime_error("refusing nonphysical model");
    for (int i = 0; i < 5; i++)
      r.number(); // old counts and scores never enter the new evaluation
    auto temperature = [&] {
      if (withTemp)
        return r.number();
      if (r.text.empty() || r.text.front() != ',')
        throw runtime_error("unexpected model temperature");
      r.text.remove_prefix(1);
      return 0.;
    };
    double ref = temperature();
    r.number(); // old out-of-range count
    Fit model{};
    for (int i = 0; i < 8; i++) {
      model.beta[i] = r.number();
      if (!thermal && i >= 4 && model.beta[i] != 0)
        throw runtime_error("unexpected thermal coefficient");
    }
    r.number(); // old baseline
    double lo = temperature(), hi = temperature();
    if (lo > ref || ref > hi || (thermal && hi - lo < 3) ||
        !physical(model, lo - ref, hi - ref))
      throw runtime_error("invalid model parameters or temperature range");
    if (r.name() + ":" != cfg.signal || r.number() != cfg.window ||
        r.number() != cfg.minSpeed)
      throw runtime_error("model signal or window settings do not match");
    r.finish();
    auto te = blocks(test, axis, cfg, ref, thermal);
    auto outside = thermal ? outsideRange(test, "temp:" + axis, lo, hi) : 0;
    out << axis << ',' << te.size() << ',' << score(te, model) << ','
        << outside << '\n';
  }
  if (getline(input, line) || input.bad())
    throw runtime_error("unexpected model rows or read error");
}
} // namespace
int main(int argc, char **argv) try {
  constexpr auto usage =
      "current_id train.csv test.csv [--signal iq|tau_est|motor_A] [--window "
      "frames] [--min-speed rad_s]\n"
      "current_id --evaluate model.csv test.csv [same settings as fit]\n"
      "CSV: time,q:axis,iq:axis[,temp:axis],... (rad, signed A, local "
      "degrees C)";
  if (argc == 2 && string(argv[1]) == "--help") {
    cout << usage << '\n';
    return 0;
  }
  bool frozen = argc > 1 && string(argv[1]) == "--evaluate";
  int first = frozen ? 2 : 1;
  if (argc < first + 2 || (argc - first) % 2 != 0)
    throw runtime_error(usage);
  Settings cfg;
  for (int i = first + 2; i < argc; i += 2) {
    if (string(argv[i]) == "--signal") {
      cfg.signal = string(argv[i + 1]) + ":";
      if (cfg.signal != "iq:" && cfg.signal != "tau_est:" &&
          cfg.signal != "motor_A:")
        throw runtime_error(usage);
      continue;
    }
    auto value = onboard::number(argv[i + 1]);
    if (string(argv[i]) == "--window" && value >= 8 && value < 100000 &&
        floor(value) == value)
      cfg.window = int(value);
    else if (string(argv[i]) == "--min-speed" && value > 0)
      cfg.minSpeed = value;
    else
      throw runtime_error(usage);
  }
  Log test(argv[first + 1]);
  if (filesystem::equivalent(argv[first], argv[first + 1]))
    throw runtime_error("use separate recordings");
  ostringstream out, header;
  bool torque = cfg.signal == "tau_est:";
  string unit = torque ? "Nm" : "A";
  out << setprecision(17);
  header
      << "axis,selection,physical,train_windows,test_windows,train_rmse_"
      << unit << ",fixed_test_rmse_" << unit << ",test_rmse_" << unit
      << ",ref_C,out_of_range,"
      << (torque
              ? "J_proxy,b_proxy,Fc_proxy,bias_Nm,dJ_dT,db_dT,dFc_dT,dbias_dT"
              : "J_over_K,b_over_K,Fc_over_K,bias_A,dJ_over_K_dT,db_over_K_dT,"
                "dFc_over_K_dT,dbias_dT")
      << ",baseline_rmse_" << unit
      << ",min_temp_C,max_temp_C,signal,window,min_speed";
  if (frozen) {
    out << "axis,test_windows,test_rmse_" << unit << ",out_of_range\n";
    evaluate(argv[first], header.str(), test, cfg, out);
  } else {
    Log train(argv[first]);
    auto axes = train.axes(cfg.signal);
    if (axes.empty() || axes != test.axes(cfg.signal))
      throw runtime_error("matching feedback columns required");
    out << header.str() << '\n';
    for (auto &axis : axes)
      identify(train, test, axis, cfg, out);
  }
  cout << out.str();
  return 0;
} catch (const exception &e) {
  cerr << "current_id: " << e.what() << '\n';
  return 1;
}
