// Estimate end-to-end command response using encoder travel or measured
// current.
#include "../common/csv.hpp"
#include "../common/qr.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <numeric>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
using namespace std;
using csv::number;
namespace fs = std::filesystem;
using Vec = vector<double>;
using P =
    array<double, 3>; // delay seconds, log(time constant in seconds), dead zone
constexpr const char *usage =
    R"(response_id [--current] [--duty] [--window 5] [--max-delay 0.15]
            [--max-tau 2] [--initial-speed 0] [--profile model.csv]
            [--out validation.csv] train.csv test.csv
response_id --predict model.csv [--initial-speed 0] controls.csv
response_id --evaluate model.csv [--window 5] [--initial-speed 0] test.csv
Headers: time,[joint,]command,q[,voltage] (unwrapped rad),
         time,[joint,]command,current[,voltage] (--current, A)
         time,[joint,]command[,voltage] (--predict)
Only use --duty for a normalized signed duty command with voltage in V.)";
struct Options {
  bool current = false, duty = false;
  size_t window = 5;
  double delay = .15, tau = 2, speed = 0;
  string profile, out, predict, evaluate;
  vector<string> files;
  size_t stride() const { return current ? 1 : window; }
};
bool aliases(const fs::path &a, const fs::path &b) {
  return !a.empty() && !b.empty() &&
         (fs::weakly_canonical(a) == fs::weakly_canonical(b) ||
          (fs::exists(a) && fs::exists(b) && fs::equivalent(a, b)));
}
Options parse(int argc, char **argv) {
  Options o;
  const map<string, double *> numbers{{"--max-delay", &o.delay},
                                      {"--max-tau", &o.tau},
                                      {"--initial-speed", &o.speed}};
  const map<string, string *> paths{{"--profile", &o.profile},
                                    {"--out", &o.out},
                                    {"--predict", &o.predict},
                                    {"--evaluate", &o.evaluate}};
  for (int i = 1; i < argc; ++i) {
    string flag = argv[i];
    auto value = [&]() {
      if (++i == argc)
        throw runtime_error(usage);
      return string(argv[i]);
    };
    if (flag == "--current")
      o.current = true;
    else if (flag == "--duty")
      o.duty = true;
    else if (flag == "--window") {
      double w = number(value());
      if (w < 1 || w > 100000 || floor(w) != w)
        throw runtime_error("invalid window");
      o.window = size_t(w);
    } else if (auto x = numbers.find(flag); x != numbers.end())
      *x->second = number(value());
    else if (auto x = paths.find(flag); x != paths.end()) {
      *x->second = value();
      if (x->second->empty())
        throw runtime_error(usage);
    } else if (flag.empty() || flag[0] == '-')
      throw runtime_error(usage);
    else
      o.files.push_back(flag);
  }
  if (!o.predict.empty() || !o.evaluate.empty()) {
    if (o.files.size() != 1 || o.current || o.duty || !o.profile.empty() ||
        !o.out.empty() || (!o.predict.empty() && !o.evaluate.empty()))
      throw runtime_error(usage);
  } else {
    if (o.files.size() != 2 || !(o.delay > 0 && o.tau > 0) ||
        (o.current && o.speed != 0))
      throw runtime_error(usage);
    if (aliases(o.files[0], o.files[1]))
      throw runtime_error("supply independent logs");
    for (const auto &src : o.files)
      if (aliases(src, o.profile) || aliases(src, o.out))
        throw runtime_error("output would overwrite input");
    if (aliases(o.profile, o.out))
      throw runtime_error("use distinct output files");
  }
  return o;
}
csv::Row fields(string &line) {
  if (!line.empty() && line.back() == '\r')
    line.pop_back();
  if (line.find_first_of(" \t\"") != string::npos)
    throw runtime_error("quoted or whitespace field");
  return {line};
}
struct Sample {
  double time, u, observed;
};
using Axis = vector<Sample>;
using Log = map<string, Axis>;
Log load(const string &path, const Options &o) {
  ifstream in(path);
  string line;
  if (!getline(in, line))
    throw runtime_error("cannot read " + path);
  bool named = line.rfind("time,joint,", 0) == 0;
  string expected = named ? "time,joint,command" : "time,command";
  if (o.predict.empty())
    expected += o.current ? ",current" : ",q";
  if (o.duty)
    expected += ",voltage";
  if (fields(line).text != expected)
    throw runtime_error(path + ": expected " + expected);
  Log data;
  for (size_t row = 2; getline(in, line); row++) {
    try {
      auto r = fields(line);
      double t = r.number();
      auto &samples = data[named ? r.name() : "axis"];
      double u = r.number(), y = o.predict.empty() ? r.number() : 0;
      if (!samples.empty() &&
          (t <= samples.back().time || !isfinite(t - samples.front().time)))
        throw runtime_error("non-increasing timestamp");
      if (o.duty) {
        double volts = r.number();
        if (abs(u) > 1 || volts <= 0)
          throw runtime_error("need duty in [-1,1] and positive voltage");
        u *= volts;
      }
      r.finish();
      samples.push_back({t, u, y});
    } catch (const exception &e) {
      throw runtime_error(path + ":" + to_string(row) + " " + e.what());
    }
  }
  if (in.bad() || data.empty())
    throw runtime_error("empty or incomplete " + path);
  return data;
}
struct Model {
  double delay, tau, dead, gain;
};
struct Trace {
  Vec q, y;
};
// The command is held between its actual timestamps. Split an integration
// interval when a delayed command edge falls between two encoder samples.
Trace rollout(const Axis &a, Model m, double initial, size_t limit = SIZE_MAX) {
  const size_t n = min(a.size(), limit);
  Trace r{Vec(n), Vec(n)};
  size_t edge = 0;
  double clock = 0, q = 0, y = initial, target = 0;
  auto advance = [&](double now) {
    double dt = now - clock;
    if (dt <= 0)
      return;
    double change = m.tau > 0 ? -expm1(-dt / m.tau) : 1.;
    q += dt * target + (y - target) * (m.tau * change);
    y += change * (target - y);
    clock = now;
  };
  for (size_t i = 0; i < n; ++i) {
    double t = a[i].time - a[0].time;
    while (edge < n) {
      double event = a[edge].time - a[0].time + m.delay;
      if (event >= t)
        break;
      advance(event);
      double u = a[edge++].u;
      target = m.gain * copysign(max(0., abs(u) - m.dead), u);
    }
    advance(t);
    r.q[i] = q;
    r.y[i] = y;
  }
  return r;
}
// Average rate over several ticks reduces quantization errors. No speed
// estimate from later observations is used to initialize a replay.
Vec observations(const Axis &a, const Options &o, const Trace &r = {}) {
  size_t w = o.stride();
  if (a.size() <= w)
    throw runtime_error("log shorter than observation window");
  const Vec &series = o.current ? r.y : r.q;
  auto value = [&](size_t i) {
    return series.empty() ? a[i].observed : series[i];
  };
  size_t n = series.empty() ? a.size() : series.size();
  Vec v(n - w);
  for (size_t i = w; i < n; i++)
    v[i - w] = o.current
                   ? value(i)
                   : (value(i) - value(i - w)) / (a[i].time - a[i - w].time);
  return v;
}
double percentile(Vec v, double p) {
  size_t i = size_t(p * (v.size() - 1));
  nth_element(v.begin(), v.begin() + i, v.end());
  return v[i];
}
double weight(double r, double delta) {
  return abs(r) > delta ? delta / abs(r) : 1.;
}
struct Candidate {
  Model model{};
  double loss = INFINITY;
};
struct Fit {
  const Axis &data;
  const Options &o;
  const Vec observed;
  double initial, delta;
  P upper{}, lower{};
  double medianDt;
  Fit(const Axis &a, const Options &opts)
      : data(a), o(opts), observed(observations(a, o)),
        initial(o.current ? a[0].observed : o.speed) {
    if (observed.size() < 40)
      throw runtime_error("need more training samples");
    double peak = 0;
    Vec dt;
    for (size_t i = 1; i < a.size(); i++) {
      peak = max(peak, abs(a[i - 1].u));
      dt.push_back(a[i].time - a[i - 1].time);
    }
    medianDt = percentile(dt, .5);
    double span = a.back().time - a.front().time;
    if (!isfinite(span) || peak == 0)
      throw runtime_error("missing command excitation");
    size_t changes = 0, mid = 0;
    for (size_t i = 1; i + 1 < a.size(); i++) {
      if (abs(a[i].u - a[i - 1].u) > .0001 * peak)
        changes++;
      if (abs(a[i].u) > .01 * peak && abs(a[i].u) < .98 * peak)
        mid++;
    }
    if (changes < 3 || mid < 3)
      throw runtime_error(
          "need varying command edges and several nonzero amplitudes");
    lower = {0, log(.2 * medianDt), 0};
    upper = {min(opts.delay, .2 * span), log(min(opts.tau, .25 * span)),
             .6 * peak};
    if (!isfinite(lower[1]) || !isfinite(upper[1]) || !(upper[1] > lower[1]))
      throw runtime_error("tau range too small");
    auto magnitude = observed;
    for (double &x : magnitude)
      x = abs(x);
    double level = percentile(magnitude, .95);
    if (!(level > 0 && isfinite(level)))
      throw runtime_error(
          "no measurable response; increase travel or --window");
    delta = .05 * level;
  }
  // The first-order model is affine in gain. Profile out that scalar for
  // each candidate, including the known decaying initial condition.
  Vec targets(Model m, size_t n) const {
    Vec y(observed.begin(), observed.begin() + n);
    if (initial != 0 && m.tau > 0) {
      size_t w = o.stride();
      for (size_t i = w; i < n + w; i++) {
        auto decay = [&](size_t j) {
          return exp(-(data[j].time - data[0].time) / m.tau);
        };
        y[i - w] -= o.current ? initial * decay(i)
                              : initial * m.tau * (decay(i - w) - decay(i)) /
                                    (data[i].time - data[i - w].time);
      }
    }
    return y;
  }
  Candidate trial(Model m, double bestLoss = INFINITY) const {
    m.gain = 1;
    // Reject a grid point using only a prefix.  The least squares residual
    // e is orthogonal to the response x. The tangent of the Huber loss at
    // s*e, s=min(1,delta/max|e|), gives a lower bound for ANY signed gain:
    // sum Huber(y-g*x) >= s*(2-s)*sum(e*e).
    if (isfinite(bestLoss) && observed.size() > 300) {
      size_t n = observed.size() / 3;
      auto x = observations(data, o, rollout(data, m, 0, n + o.stride()));
      auto y = targets(m, n);
      double xx = inner_product(x.begin(), x.end(), x.begin(), 0.);
      double gain =
          xx ? inner_product(x.begin(), x.end(), y.begin(), 0.) / xx : 0;
      double peak = 0, sse = 0;
      for (size_t i = 0; i < n; i++) {
        double e = abs(y[i] - gain * x[i]);
        peak = max(peak, e);
        sse += e * e;
      }
      double s = weight(peak, delta);
      if (isnormal(xx) &&
          s * (2 - s) * sse > bestLoss * observed.size() * (1 + 1e-8))
        return {};
    }
    Vec x = observations(data, o, rollout(data, m, 0));
    Vec y = targets(m, x.size());
    for (int it = 0; it < 6; it++) {
      double norm = 0, rhs = 0;
      for (size_t k = 0; k < x.size(); k++) {
        double w = it ? weight(m.gain * x[k] - y[k], delta) : 1.;
        norm += w * x[k] * x[k];
        rhs += w * x[k] * y[k];
      }
      if (!(norm > 0))
        return {};
      double old = m.gain;
      m.gain = rhs / norm;
      if (it && abs(m.gain - old) < 1e-10 * (abs(m.gain) + 1e-10))
        break;
    }
    double loss = 0;
    for (size_t i = 0; i < x.size(); i++) {
      double err = abs(m.gain * x[i] - y[i]);
      loss += err <= delta ? err * err : delta * (2 * err - delta);
    }
    return isfinite(loss) ? Candidate{m, loss / x.size()} : Candidate{};
  }
  // In slow trajectories delay and tau can move in opposite directions
  // with little effect on phase. A joint Gauss-Newton step follows this
  // valley even when its slope is very different from the grid spacing.
  P localStep(const Model &m) const {
    auto base = observations(data, o, rollout(data, m, initial));
    P p{m.delay, log(m.tau), m.dead}, change{};
    array<Vec, 4> columns;
    for (int j = 0; j < 4; j++) {
      auto shifted = p;
      if (j < 3)
        shifted[j] += (upper[j] - lower[j]) * 1e-5;
      Model q{shifted[0], exp(shifted[1]), shifted[2],
              m.gain * (j == 3 ? 1.00001 : 1.)};
      columns[j] = observations(data, o, rollout(data, q, initial));
    }
    lsq::QR<4> qr(4);
    for (size_t k = 0; k < base.size(); k++) {
      lsq::QR<4>::Row row;
      for (int j = 0; j < 4; j++)
        row[j] = columns[j][k] - base[k];
      row[4] = observed[k] - base[k];
      qr.add(row, sqrt(weight(row[4], delta)));
    }
    runtime_error failure(
        "rank deficient response; vary amplitudes and timing");
    for (int j = 0; j < 4; j++)
      if (qr.columnNorm(j) < delta * 1e-12 * sqrt(base.size()))
        throw failure;
    auto rhs = qr.solve(1e-4, 0., failure);
    // Solve for gain jointly but re-profile it at each candidate.
    for (int i = 0; i < 3; i++)
      change[i] = rhs[i] * (upper[i] - lower[i]) * 1e-5;
    return change;
  }
  Candidate solve() const {
    // Search delay and dead zone linearly and time constant on a log grid.
    // Refine on a bounded 3-D stencil; coupled moves resolve the d/tau valley.
    array<int, 3> count{int(min(20., max(2., ceil(upper[0] / medianDt)))),
                        int(ceil((upper[1] - lower[1]) / log(2.))), 6};
    P step{}, bestP{};
    for (int j = 0; j < 3; j++)
      step[j] = (upper[j] - lower[j]) / count[j];
    Candidate best;
    // Adjacent 3-D stencil passes share candidates at the same resolution.
    set<P> visited;
    auto consider = [&](const P &p, bool screen = false) {
      if (!screen && !visited.insert(p).second)
        return;
      auto fit =
          trial({p[0], exp(p[1]), p[2], 1}, screen ? best.loss : INFINITY);
      if (fit.loss < best.loss) {
        best = fit;
        bestP = p;
      }
    };
    for (int i = 0; i <= count[0]; i++)
      for (int j = 0; j <= count[1]; j++)
        for (int k = 0; k <= count[2]; k++)
          consider({i * step[0], lower[1] + j * step[1], k * step[2]}, true);
    if (!isfinite(best.loss))
      throw runtime_error("no finite response model");
    for (int level = 0; level < 15; level++) {
      visited.clear();
      for (auto &value : step)
        value *= .5;
      for (int pass = 0; pass < 6; pass++) {
        P start = bestP;
        for (int i = -1; i <= 1; i++)
          for (int j = -1; j <= 1; j++)
            for (int k = -1; k <= 1; k++) {
              P p{start[0] + step[0] * i, start[1] + step[1] * j,
                  start[2] + step[2] * k};
              bool valid = p != start;
              for (int h = 0; h < 3; h++)
                valid = valid && p[h] >= lower[h] && p[h] <= upper[h];
              if (valid)
                consider(p);
            }
        if (bestP == start)
          break;
      }
    }
    for (int it = 0; it < 20; it++) {
      auto change = localStep(best.model);
      double previous = best.loss;
      for (double alpha = 1; alpha >= 1. / 256; alpha *= .5) {
        P candidate{};
        for (int j = 0; j < 3; j++)
          candidate[j] =
              clamp(bestP[j] + alpha * change[j], lower[j], upper[j]);
        consider(candidate);
        if (best.loss < previous)
          break;
      }
      if (previous - best.loss <= 1e-11 * previous)
        break;
    }
    if (bestP[0] >= upper[0] - step[0] || bestP[1] >= upper[1] - step[1] ||
        bestP[1] <= lower[1] + step[1] || bestP[2] >= upper[2] - step[2])
      cerr << "warning: solution at search limit, check sample rate, response "
              "model and bounds\n";
    return best;
  }
};
struct Score {
  Trace trajectory;
  Vec predicted;
  double rmse = 0, qrmse = 0;
};
Score score(const Axis &a, const Options &o, Model m) {
  Score r;
  auto y = observations(a, o);
  r.trajectory = rollout(a, m, o.current ? a[0].observed : o.speed);
  r.predicted = observations(a, o, r.trajectory);
  for (size_t i = 0; i < y.size(); i++)
    r.rmse += pow(y[i] - r.predicted[i], 2);
  r.rmse = sqrt(r.rmse / y.size());
  if (!o.current) {
    for (size_t i = 1; i < a.size(); i++)
      r.qrmse += pow(a[i].observed - a[0].observed - r.trajectory.q[i], 2);
    r.qrmse = sqrt(r.qrmse / (a.size() - 1));
  }
  if (!isfinite(r.qrmse) || !isfinite(r.rmse))
    throw runtime_error("nonfinite prediction");
  return r;
}
constexpr const char *profileHead =
    "joint,target,input,delay_s,tau_s,deadzone,gain";
string descriptor(const Options &o) {
  return string(o.current ? "current" : "speed") + "," +
         (o.duty ? "duty_V" : "command");
}
void writeModel(ostream &out, const string &name, const Options &o, Model m) {
  out << name << ',' << descriptor(o) << ',' << m.delay << ',' << m.tau << ','
      << m.dead << ',' << m.gain;
}
void replay(Options o) {
  ifstream f(o.evaluate.empty() ? o.predict : o.evaluate);
  string line;
  if (!getline(f, line) || fields(line).text != profileHead)
    throw runtime_error("invalid response profile");
  map<string, Model> models;
  while (getline(f, line)) {
    auto row = fields(line);
    string name = row.name(), target = row.name(), input = row.name();
    if (models.empty()) {
      o.current = target == "current";
      o.duty = input == "duty_V";
    }
    if (target + "," + input != descriptor(o))
      throw runtime_error("invalid or mixed profile modes");
    Model m{row.number(), row.number(), row.number(), row.number()};
    row.finish();
    if (m.delay < 0 || m.tau <= 0 || m.dead < 0 || m.gain == 0 ||
        !models.emplace(name, m).second)
      throw runtime_error("invalid model parameters or duplicate channel");
  }
  if (models.empty() || f.bad() || (o.current && o.speed != 0))
    throw runtime_error(usage);
  auto input = load(o.files[0], o);
  if (input.size() != models.size())
    throw runtime_error("joint mismatch");
  for (const auto &[name, a] : input)
    if (!models.count(name))
      throw runtime_error("unknown joint: " + name);
  if (!o.evaluate.empty()) {
    map<string, double> errors;
    for (const auto &[name, a] : input)
      errors[name] = score(a, o, models.at(name)).rmse;
    cout << "joint,test_rmse\n";
    for (const auto &[name, rmse] : errors)
      cout << name << ',' << rmse << '\n';
    return;
  }
  cout << (o.current ? "time,joint,current_A\n"
                     : "time,joint,relative_q_rad,speed_rad_s\n");
  for (const auto &[name, a] : input) {
    auto r = rollout(a, models.at(name), o.speed);
    for (size_t i = 0; i < a.size(); i++) {
      if (!isfinite(r.q[i]) || !isfinite(r.y[i]))
        throw runtime_error("nonfinite replay");
      cout << a[i].time << ',' << name << ',';
      if (!o.current)
        cout << r.q[i] << ',';
      cout << r.y[i] << '\n';
    }
  }
}
ofstream create(const string &path, const char *header) {
  ofstream f;
  if (!path.empty()) {
    f.exceptions(ios::failbit | ios::badbit);
    f.open(path);
    f << setprecision(17) << header << '\n';
  }
  return f;
}
} // namespace
int main(int argc, char **argv) try {
  if (argc == 2 && string(argv[1]) == "--help") {
    cout << usage << '\n';
    return 0;
  }
  Options o = parse(argc, argv);
  cout << setprecision(15);
  if (!o.predict.empty() || !o.evaluate.empty()) {
    replay(o);
    return 0;
  }
  auto train = load(o.files[0], o), test = load(o.files[1], o);
  if (train.size() != test.size())
    throw runtime_error("joint mismatch");
  map<string, pair<Model, Model>> fits;
  for (const auto &[name, a] : train) {
    if (!test.count(name))
      throw runtime_error("joint mismatch");
    if (test.at(name).size() <= o.stride())
      throw runtime_error("test log shorter than observation window");
    Fit fit(a, o);
    auto base = fit.trial({0, 0, 0, 1});
    if (!isfinite(base.loss))
      throw runtime_error("cannot fit proportional baseline");
    fits[name] = {fit.solve().model, base.model};
    cerr << name << ": trained with Huber threshold " << fit.delta << '\n';
  }
  auto profile = create(o.profile, profileHead);
  auto out = create(o.out, "time,joint,measured,predicted,baseline,measured_q,"
                           "predicted_q,baseline_q");
  cout << profileHead
       << ",train_rmse,test_rmse,baseline_rmse,test_q_rmse,baseline_q_rmse\n";
  for (const auto &[name, pair] : fits) {
    auto [m, b] = pair;
    const auto &a = test.at(name);
    auto result = score(a, o, m), base = score(a, o, b);
    if (profile.is_open()) {
      writeModel(profile, name, o, m);
      profile << '\n';
    }
    writeModel(cout, name, o, m);
    cout << ',' << score(train.at(name), o, m).rmse << ',' << result.rmse << ','
         << base.rmse << ',';
    if (o.current)
      cout << ',';
    else
      cout << result.qrmse << ',' << base.qrmse;
    cout << '\n';
    if (result.rmse >= base.rmse)
      cerr << name << ": no held-out improvement over proportional model\n";
    if (out.is_open()) {
      auto y = observations(a, o);
      for (size_t j = 0; j < y.size(); j++) {
        size_t k = j + o.stride();
        out << a[k].time << ',' << name << ',' << y[j] << ','
            << result.predicted[j] << ',' << base.predicted[j] << ',';
        if (!o.current)
          out << a[k].observed << ',' << a[0].observed + result.trajectory.q[k]
              << ',' << a[0].observed + base.trajectory.q[k];
        else
          out << ",,";
        out << '\n';
      }
    }
  }
  for (auto file : {&profile, &out})
    if (file->is_open())
      file->close();
  return 0;
} catch (const exception &e) {
  cerr << "response_id: " << e.what() << '\n';
  return 1;
}
