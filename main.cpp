#include "src/power.hpp"
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
using namespace std;
using namespace sid;
namespace {
const char *usage =
    R"(sysid [options] model.xml train.csv test.csv [test2.csv ...]
  --onboard                 named time,q:joint,u:joint,... CSV (scalar joints)
  --from-rest               allow omitted initial velocities/filter states
  --iq-map FILE             use measured iq instead of command (requires K25)
  --cold-start C            missing initial T and ambient = C, relaxed pack
  --soc X                   missing initial charge fraction [0,1]
  --iq-weight W             winding current residual weight with --power
  --power FILE              coupled DC drives, battery, and thermal model
  --volts W --amps W        add weighted bus voltage/current residuals
  --watts W                 add weighted pack power residuals
  --thermal W               add winding, housing and pack temperature errors
  --replay                  predict from XML/MJB without fitting (one or more CSVs)
  --solver lm|de|hybrid     local, differential evolution, or DE then LM
  --params FILE             lines: type target[,target] lower upper
  --train FILE              additional training trajectory (repeatable)
  --window N                train on N transitions at a time (default full)
  --velocity W              additional velocity residual multiplier (s)
  --translation W           position multiplier (rad/m, default 1)
  --huber D                 Huber threshold after weighting (default L2)
  --iterations N            maximum LM updates (20)
  --generations N           DE generations (30)
  --population N            DE population (24, minimum 4)
  --seed N                  DE RNG seed (42)
  --threads N               maximum worker threads (8)
  --out DIR                 output directory (default current directory)
CSV: time, all qpos, all qvel, all ctrl, all act (no header, MuJoCo order).
With --power append ambient, SOC, pack T, polarization voltage, winding T[nu],
case T[nu], pack voltage, pack current. See power/README.md for missing data.
)";
}
int main(int argc, char **argv) try {
  Options o;
  Settings cfg;
  vector<string> paths, additional;
  string config, powerFile, output = ".";
  bool replay = false;
  for (int i = 1; i < argc; i++) {
    string key = argv[i];
    if (key == "--onboard") {
      cfg.onboard = true;
      continue;
    }
    if (key == "--from-rest") {
      cfg.fromRest = true;
      continue;
    }
    if (key == "--replay") {
      replay = true;
      continue;
    }
    if (key == "--help") {
      cout << usage;
      return 0;
    }
    if (key.rfind("--", 0) != 0) {
      paths.push_back(key);
      continue;
    }
    if (++i >= argc)
      throw runtime_error("missing value: " + key);
    string value = argv[i];
    auto number = [&]() {
      size_t pos;
      double x = stod(value, &pos);
      if (pos != value.size() || !isfinite(x) || x < 0)
        throw runtime_error("invalid " + key);
      return x;
    };
    auto integer = [&](int low, int high) {
      double x = number();
      if (x < low || x > high || floor(x) != x)
        throw runtime_error("out of range: " + key);
      return int(x);
    };
    if (key == "--iq-map")
      cfg.iqMap = value;
    else if (key == "--cold-start") {
      size_t n;
      cfg.cold = stod(value, &n);
      if (n != value.size() || !isfinite(cfg.cold) || cfg.cold <= -273.15)
        throw runtime_error("invalid temperature");
    } else if (key == "--soc") {
      cfg.soc = number();
      if (cfg.soc > 1)
        throw runtime_error("--soc expects [0,1]");
    } else if (key == "--iq-weight")
      cfg.iqWeight = number();
    else if (key == "--power")
      powerFile = value;
    else if (key == "--volts")
      cfg.volts = number();
    else if (key == "--amps")
      cfg.amps = number();
    else if (key == "--watts")
      cfg.watts = number();
    else if (key == "--thermal")
      cfg.thermal = number();
    else if (key == "--params")
      config = value;
    else if (key == "--out")
      output = value;
    else if (key == "--train")
      additional.push_back(value);
    else if (key == "--solver")
      o.solver = value;
    else if (key == "--iterations")
      o.iterations = integer(1, 10000);
    else if (key == "--generations")
      o.generations = integer(1, 10000);
    else if (key == "--population")
      o.population = integer(4, 10000);
    else if (key == "--threads")
      o.threads = integer(1, 128);
    else if (key == "--seed")
      o.seed = integer(0, 2147483647);
    else if (key == "--huber")
      o.huber = number();
    else if (key == "--velocity")
      cfg.velocity = number();
    else if (key == "--translation")
      cfg.translation = number();
    else if (key == "--window")
      cfg.window = integer(1, 2147483647);
    else
      throw runtime_error("unknown option " + key);
  }
  if (paths.size() < (replay ? 2u : 3u) || cfg.translation == 0 ||
      (replay && (!config.empty() || !additional.empty() || cfg.window ||
                  cfg.volts || cfg.amps || cfg.watts || cfg.thermal)) ||
      (powerFile.empty() &&
       (cfg.volts || cfg.amps || cfg.watts || cfg.thermal)) ||
      (o.solver != "lm" && o.solver != "de" && o.solver != "hybrid"))
    throw runtime_error(usage);
  if ((!cfg.onboard && (cfg.fromRest || !cfg.iqMap.empty())) ||
      ((!cfg.onboard || powerFile.empty()) &&
       (isfinite(cfg.cold) || isfinite(cfg.soc) || cfg.iqWeight)) ||
      (cfg.iqWeight && replay) || (!cfg.iqMap.empty() && !powerFile.empty()))
    throw runtime_error(
        "use --onboard with --iq-map OR with --power for electrical options");
  char error[2048] = {};
  Model model(filesystem::path(paths[0]).extension() == ".mjb"
                  ? mj_loadModel(paths[0].c_str(), nullptr)
                  : mj_loadXML(paths[0].c_str(), nullptr, error, sizeof error),
              mj_deleteModel);
  auto m = model.get();
  if (!m)
    throw runtime_error(*error ? error : "cannot load model");
  if (!m->nv || m->nmocap)
    throw runtime_error("need movable joints and no external mocap inputs");
  if (!powerFile.empty())
    cfg.power = make_shared<Power>(Power::load(powerFile, m));
  Spec spec = replay ? Spec{} : parameters(m, config, cfg.power.get());
  Vec start;
  vector<Bound> bounds;
  for (auto &p : spec) {
    start.push_back(p.initial);
    bounds.push_back(p.bound);
  }
  vector<Recording> train, test;
  auto load = [&](const string &path, bool fitting) {
    for (auto &t : train)
      if (filesystem::equivalent(path, t.path))
        throw runtime_error("training file repeated: " + path);
    Settings mode = cfg;
    if (!fitting)
      mode.window = 0;
    (fitting ? train : test).push_back(readTrace(path, m, mode));
  };
  load(paths[1], !replay);
  for (auto &path : additional)
    load(path, true);
  for (size_t i = 2; i < paths.size(); i++)
    load(paths[i], false);
  if (cfg.power && !replay) {
    bool iq = false, volts = false, amps = false, watts = false,
         thermal = false;
    for (auto &t : train)
      for (size_t i = 0; i < t.rows.size(); i++) {
        auto x = t.rows[i].data() + t.rows[i].size() - extraColumns(m);
        if (i + 1 < t.rows.size()) {
          if (!t.currents.empty())
            for (double a : t.currents[i])
              iq |= isfinite(a);
          double v = x[4 + 2 * m->nu], a = x[5 + 2 * m->nu];
          volts |= isfinite(v);
          amps |= isfinite(a);
          watts |= isfinite(v * a);
        }
        if (i) {
          thermal |= isfinite(x[2]);
          for (int j = 0; j < 2 * m->nu; j++)
            thermal |= isfinite(x[4 + j]);
        }
      }
    if ((cfg.iqWeight && !iq) || (cfg.volts && !volts) || (cfg.amps && !amps) ||
        (cfg.watts && !watts) || (cfg.thermal && !thermal))
      throw runtime_error(
          "no measurements for requested electrical/thermal objective");
  }
  // Do not overwrite recordings, the original model or calibration files.
  auto inputs = paths;
  if (!cfg.iqMap.empty())
    inputs.push_back(cfg.iqMap);
  inputs.insert(inputs.end(), additional.begin(), additional.end());
  if (!config.empty())
    inputs.push_back(config);
  vector<string> outputs;
  if (!replay)
    outputs = {"parameters.csv", "fit.csv", "fitted.mjb"};
  if (cfg.power) {
    inputs.insert(inputs.end(), cfg.power->inputs.begin(),
                  cfg.power->inputs.end());
    if (!replay) {
      outputs.push_back("battery.csv");
      outputs.push_back("power.txt");
      for (int j = 0; j < m->nu; j++)
        outputs.push_back("motor_" + to_string(j) + ".csv");
    }
    for (size_t i = 0; i < train.size() + test.size(); i++)
      outputs.push_back("power_" + to_string(i) + ".csv");
  }
  for (auto &file : outputs) {
    auto path = filesystem::path(output) / file;
    if (filesystem::exists(path))
      for (auto &input : inputs)
        if (filesystem::equivalent(path, input))
          throw runtime_error("output would overwrite input: " + input);
  }
  auto p =
      replay
          ? Vec{}
          : optimize(
                [&](const Vec &x) { return simulate(m, spec, x, train, cfg); },
                start, bounds, o);
  filesystem::create_directories(output);
  size_t sequence = 0;
  bool linear = false, angular = false;
  for (int k = 0; k < m->nv; k++)
    if (hasLinear(m, k))
      linear = true;
    else
      angular = true;
  cout << "trace,"
       << (linear ? "initial_rmse,fitted_rmse" : "initial_rad,fitted_rad")
       << ",improvement_percent,split";
  if (angular)
    cout << ",before_angle_rad,after_angle_rad,before_rad_s,after_rad_s";
  if (linear)
    cout << ",before_m,after_m,before_m_s,after_m_s";
  if (cfg.power)
    cout << ",power_file,drawn_Wh,regen_Wh,net_Wh,shaft_Wh,copper_Wh,drive_"
            "loss_Wh,pack_heat_Wh,min_bus_V,peak_abs_A,peak_winding_C,end_soc,"
            "end_pack_C,extrapolated,voltage_rmse_V,current_rmse_A,pack_rmse_C,"
            "winding_rmse_C,case_rmse_C,power_rmse_W,measured_net_Wh";
  if (cfg.onboard && cfg.power)
    cout << ",iq_rmse_A";
  cout << '\n' << setprecision(10);
  for (auto records : {&train, &test})
    for (auto &t : *records) {
      Energy energy;
      ofstream stream;
      string file = "power_" + to_string(sequence++) + ".csv";
      if (cfg.power) {
        auto path = filesystem::path(output) / file;
        stream.exceptions(ios::badbit | ios::failbit);
        stream.open(path);
      }
      auto b = measure(m, spec, p, t, cfg, cfg.power ? &energy : nullptr,
                       cfg.power ? &stream : nullptr);
      if (cfg.power)
        stream.close();
      auto a = replay ? b : measure(m, {}, {}, t, cfg);
      cout << quotedCSV(t.path) << ',' << a.q << ',' << b.q << ',';
      if (a.q > 0)
        cout << 100 * (1 - b.q / a.q);
      cout << (replay ? ",replay" : records == &train ? ",train" : ",test");
      if (angular)
        cout << ',' << a.angle << ',' << b.angle << ',' << a.angularVelocity
             << ',' << b.angularVelocity;
      if (linear)
        cout << ',' << a.position << ',' << b.position << ','
             << a.linearVelocity << ',' << b.linearVelocity;
      if (cfg.power) {
        auto &e = energy;
        cout << ',' << file << ',' << e.drawn / 3600 << ','
             << e.recovered / 3600 << ',' << (e.drawn - e.recovered) / 3600
             << ',' << e.mechanical / 3600 << ',' << e.copper / 3600 << ','
             << e.driveLoss / 3600 << ',' << e.packHeat / 3600 << ',' << e.minV
             << ',' << e.peakA << ',' << e.peakWinding << ',' << e.endSoc << ','
             << e.endBatteryT << ',' << e.extrapolated;
        for (auto &error : {e.voltage, e.current, e.packTemp, e.windingTemp,
                            e.caseTemp, e.power}) {
          cout << ',';
          if (error.count)
            cout << sqrt(error.sum / error.count);
        }
        cout << ',';
        if (size_t(e.power.count) + 1 == t.rows.size())
          cout << e.observedJoules / 3600;
        if (cfg.onboard) {
          cout << ',';
          if (e.iq.count)
            cout << sqrt(e.iq.sum / e.iq.count);
        }
        if (e.extrapolated)
          cerr << "warning: pack outside calibration envelope in " << t.path
               << '\n';
      }
      cout << '\n';
    }
  if (replay)
    return 0;
  if (cfg.power)
    cfg.power->fitted(spec, p).save(output);
  filesystem::current_path(output);
  save(m, spec, p);
  return 0;
} catch (const exception &e) {
  cerr << "sysid: " << e.what() << '\n';
  return 1;
}
