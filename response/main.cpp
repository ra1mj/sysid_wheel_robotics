// Estimate end-to-end command response using encoder travel or measured
// current.
#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
using namespace std;
using Vec = vector<double>;
using P =
    array<double, 3>; // delay seconds, log(time constant in seconds), dead zone
constexpr const char *usage =
    R"(response_id [--current] [--duty] [--window 5] [--max-delay 0.15]
            [--max-tau 2] [--initial-speed 0] [--profile model.csv]
            [--out validation.csv] train.csv test.csv
response_id --predict model.csv [--initial-speed 0] controls.csv
Headers: time,[joint,]command,q[,voltage] (unwrapped rad),
         time,[joint,]command,current[,voltage] (--current, A)
         time,[joint,]command[,voltage] (--predict)
Only use --duty for a normalized signed duty command with voltage in V.)";
struct Options {
  bool current = false, duty = false;
  size_t window = 5;
  double delay = .15, tau = 2, speed = 0;
  string profile, out, predict;
  vector<string> files;
};
double number(const string &s) {
  size_t n = 0;
  double x = stod(s, &n);
  if (!isfinite(x) || n != s.size())
    throw runtime_error("expected finite number");
  return x;
}
Options parse(int argc, char **argv) {
  Options o;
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
    } else if (flag == "--max-delay")
      o.delay = number(value());
    else if (flag == "--max-tau")
      o.tau = number(value());
    else if (flag == "--initial-speed")
      o.speed = number(value());
    else if (flag == "--out")
      o.out = value();
    else if (flag == "--profile")
      o.profile = value();
    else if (flag == "--predict")
      o.predict = value();
    else if (flag.empty() || flag[0] == '-')
      throw runtime_error(usage);
    else
      o.files.push_back(flag);
  }
  if (!o.predict.empty()) {
    if (o.files.size() != 1 || o.current || o.duty || !o.profile.empty() ||
        !o.out.empty())
      throw runtime_error(usage);
  } else {
    if (o.files.size() != 2 || !(o.delay > 0 && o.tau > 0) ||
        (o.current && o.speed != 0))
      throw runtime_error(usage);
    if (filesystem::equivalent(o.files[0], o.files[1]))
      throw runtime_error("supply independent logs");
    for (const string &dest : {o.profile, o.out})
      if (!dest.empty() && filesystem::exists(dest))
        for (const string &src : o.files)
          if (filesystem::equivalent(src, dest))
            throw runtime_error("output would overwrite input");
    if (!o.profile.empty() && !o.out.empty() &&
        (filesystem::weakly_canonical(o.profile) ==
             filesystem::weakly_canonical(o.out) ||
         (filesystem::exists(o.profile) && filesystem::exists(o.out) &&
          filesystem::equivalent(o.profile, o.out))))
      throw runtime_error("use distinct output files");
  }
  return o;
}
vector<string> split(string line) {
  if (!line.empty() && line.back() == '\r')
    line.pop_back();
  vector<string> v;
  istringstream row(line);
  for (string field; getline(row, field, ',');) {
    if (field.empty() || field.find_first_of(" \t\"") != string::npos)
      throw runtime_error("empty, quoted or whitespace field");
    v.push_back(field);
  }
  if (line.empty() || line.back() == ',')
    throw runtime_error("empty field");
  return v;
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
  if (!line.empty() && line.back() == '\r')
    line.pop_back();
  if (line != expected)
    throw runtime_error(path + ": expected " + expected);
  size_t columns = split(expected).size(), row = 1;
  Log data;
  while (getline(in, line)) {
    ++row;
    try {
      auto items = split(line);
      if (items.size() != columns)
        throw runtime_error("wrong number of columns");
      auto &samples = data[named ? items[1] : "axis"];
      double t = number(items[0]), u = number(items[1 + named]);
      if (!samples.empty() &&
          (t <= samples.back().time || !isfinite(t - samples.front().time)))
        throw runtime_error("non-increasing timestamp");
      if (o.duty) {
        double volts = number(items.back());
        if (abs(u) > 1 || volts <= 0)
          throw runtime_error("need duty in [-1,1] and positive voltage");
        u *= volts;
      }
      samples.push_back(
          {t, u, o.predict.empty() ? number(items[2 + named]) : 0.});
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
Trace rollout(const Axis &a, Model m, double initial) {
  const size_t n = a.size();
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
Vec observations(const Axis &a, const Options &o) {
  size_t w = o.current ? 1 : o.window;
  if (a.size() <= w)
    throw runtime_error("log shorter than observation window");
  Vec v(a.size() - w);
  for (size_t i = w; i < a.size(); i++)
    v[i - w] = o.current ? a[i].observed
                         : (a[i].observed - a[i - w].observed) /
                               (a[i].time - a[i - w].time);
  return v;
}
Vec response(const Axis &a, const Options &o, const Trace &r) {
  size_t w = o.current ? 1 : o.window;
  Vec v(a.size() - w);
  for (size_t i = w; i < a.size(); i++)
    v[i - w] = o.current ? r.y[i]
                         : (r.q[i] - r.q[i - w]) / (a[i].time - a[i - w].time);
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
  Candidate trial(Model m) const {
    m.gain = 1;
    Vec x = response(data, o, rollout(data, m, 0));
    Vec y = observed;
    if (initial != 0 && m.tau > 0) {
      size_t w = o.current ? 1 : o.window;
      for (size_t i = w; i < data.size(); i++) {
        auto decay = [&](size_t j) {
          return exp(-(data[j].time - data[0].time) / m.tau);
        };
        y[i - w] -= o.current ? initial * decay(i)
                              : initial * m.tau * (decay(i - w) - decay(i)) /
                                    (data[i].time - data[i - w].time);
      }
    }
    for (int it = 0; it < 6; it++) {
      double norm = 0, rhs = 0;
      for (size_t k = 0; k < x.size(); k++) {
        double w = it ? weight(m.gain * x[k] - y[k], delta) : 1.;
        norm += w * x[k] * x[k];
        rhs += w * x[k] * y[k];
      }
      if (!(norm > 0))
        return {};
      double next = rhs / norm;
      if (it && abs(next - m.gain) < 1e-10 * (abs(next) + 1e-10)) {
        m.gain = next;
        break;
      }
      m.gain = next;
    }
    double loss = 0;
    for (size_t i = 0; i < x.size(); i++) {
      double err = abs(m.gain * x[i] - y[i]);
      loss += err <= delta ? err * err : delta * (2 * err - delta);
    }
    if (!isfinite(loss))
      return {};
    return {m, loss / x.size()};
  }
  Candidate evaluate(P p) const { return trial({p[0], exp(p[1]), p[2], 1}); }
  // In slow trajectories delay and tau can move in opposite directions
  // with little effect on phase. A joint Gauss-Newton step follows this
  // valley even when its slope is very different from the grid spacing.
  bool localStep(const Model &m, P &change) const {
    array<Vec, 4> cols;
    double R[4][4]{}, rhs[4]{};
    auto base = response(data, o, rollout(data, m, initial));
    Vec weights(base.size());
    for (size_t k = 0; k < base.size(); k++)
      weights[k] = sqrt(weight(base[k] - observed[k], delta));
    P p{m.delay, log(m.tau), m.dead};
    for (int j = 0; j < 4; j++) {
      P shifted = p;
      if (j < 3)
        shifted[j] += (upper[j] - lower[j]) * 1e-5;
      Model q{shifted[0], exp(shifted[1]), shifted[2],
              m.gain * (j == 3 ? 1.00001 : 1.)};
      auto d = response(data, o, rollout(data, q, initial));
      double length = 0;
      for (size_t k = 0; k < d.size(); k++) {
        d[k] = (d[k] - base[k]) * weights[k];
        length += d[k] * d[k];
      }
      if (!isfinite(length) || sqrt(length / d.size()) < delta * 1e-12 ||
          length == 0)
        return false;
      // Modified Gram-Schmidt QR on the weighted differences. Check
      // independence relative to each original column (units differ).
      for (int l = 0; l < j; l++) {
        for (size_t k = 0; k < d.size(); k++)
          R[l][j] += d[k] * cols[l][k];
        for (size_t k = 0; k < d.size(); k++)
          d[k] -= R[l][j] * cols[l][k];
      }
      double residual = 0;
      for (double x : d)
        residual += x * x;
      if (!isfinite(residual) || residual < 1e-8 * length)
        return false;
      R[j][j] = sqrt(residual);
      for (size_t k = 0; k < d.size(); k++) {
        d[k] /= R[j][j];
        rhs[j] += d[k] * (observed[k] - base[k]) * weights[k];
      }
      cols[j] = std::move(d);
    }
    for (int i = 3; i >= 0; i--) {
      for (int j = i + 1; j < 4; j++)
        rhs[i] -= R[i][j] * rhs[j];
      rhs[i] /= R[i][i];
      if (!isfinite(rhs[i]))
        return false;
    }
    // Solve for gain jointly but re-profile it at each candidate.
    for (int i = 0; i < 3; i++)
      change[i] = rhs[i] * (upper[i] - lower[i]) * 1e-5;
    return true;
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
    auto consider = [&](const P &p) {
      auto fit = evaluate(p);
      if (fit.loss < best.loss) {
        best = fit;
        bestP = p;
      }
    };
    for (int i = 0; i <= count[0]; i++)
      for (int j = 0; j <= count[1]; j++)
        for (int k = 0; k <= count[2]; k++)
          consider({i * step[0], lower[1] + j * step[1], k * step[2]});
    if (!isfinite(best.loss))
      throw runtime_error("no finite response model");
    for (int level = 0; level < 15; level++) {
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
      P change{};
      if (!localStep(best.model, change))
        throw runtime_error(
            "rank deficient response; vary amplitudes and timing");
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
  r.predicted = response(a, o, r.trajectory);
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
void predict(Options o) {
  ifstream f(o.predict);
  string line;
  if (!getline(f, line) ||
      (line != profileHead && line != string(profileHead) + "\r"))
    throw runtime_error("invalid response profile");
  map<string, Model> models;
  while (getline(f, line)) {
    auto r = split(line);
    if (r.size() != 7 || (r[1] != "current" && r[1] != "speed") ||
        (r[2] != "duty_V" && r[2] != "command"))
      throw runtime_error("invalid profile fields");
    if (models.empty()) {
      o.current = r[1] == "current";
      o.duty = r[2] == "duty_V";
    }
    if (r[1] + "," + r[2] != descriptor(o))
      throw runtime_error("mixed profile modes");
    Model m{number(r[3]), number(r[4]), number(r[5]), number(r[6])};
    if (m.delay < 0 || m.tau <= 0 || m.dead < 0 || m.gain == 0 ||
        !models.emplace(r[0], m).second)
      throw runtime_error("invalid model parameters or duplicate channel");
  }
  if (models.empty() || f.bad() || (o.current && o.speed != 0))
    throw runtime_error(usage);
  auto input = load(o.files[0], o);
  if (input.size() != models.size())
    throw runtime_error("joint mismatch");
  cout << (o.current ? "time,joint,current_A\n"
                     : "time,joint,relative_q_rad,speed_rad_s\n");
  for (const auto &[name, a] : input) {
    if (!models.count(name))
      throw runtime_error("unknown joint: " + name);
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
ofstream create(const string &path) {
  ofstream f;
  f.exceptions(ios::failbit | ios::badbit);
  f.open(path);
  f << setprecision(17);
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
  if (!o.predict.empty()) {
    predict(o);
    return 0;
  }
  auto train = load(o.files[0], o), test = load(o.files[1], o);
  if (train.size() != test.size())
    throw runtime_error("joint mismatch");
  map<string, pair<Model, Model>> fits;
  for (const auto &[name, a] : train) {
    if (!test.count(name))
      throw runtime_error("joint mismatch");
    if (test.at(name).size() <= (o.current ? 1 : o.window))
      throw runtime_error("test log shorter than observation window");
    Fit fit(a, o);
    auto base = fit.trial({0, 0, 0, 1});
    if (!isfinite(base.loss))
      throw runtime_error("cannot fit proportional baseline");
    auto model = fit.solve().model;
    fits[name] = {model, base.model};
    cerr << name << ": trained with Huber threshold " << fit.delta << '\n';
  }
  ofstream profile, out;
  if (!o.profile.empty()) {
    profile = create(o.profile);
    profile << profileHead << '\n';
  }
  if (!o.out.empty()) {
    out = create(o.out);
    out << "time,joint,measured,predicted,baseline,measured_q,predicted_q,"
           "baseline_q\n";
  }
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
    if (!o.current)
      cout << result.qrmse;
    cout << ',';
    if (!o.current)
      cout << base.qrmse;
    cout << '\n';
    if (result.rmse >= base.rmse)
      cerr << name << ": no held-out improvement over proportional model\n";
    if (out.is_open()) {
      auto y = observations(a, o);
      for (size_t j = 0; j < y.size(); j++) {
        size_t k = j + (o.current ? 1 : o.window);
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
  if (profile.is_open())
    profile.close();
  if (out.is_open())
    out.close();
  return 0;
} catch (const exception &e) {
  cerr << "response_id: " << e.what() << '\n';
  return 1;
}
