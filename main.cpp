#include "src/model.hpp"
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <stdexcept>
using namespace std;
using namespace sid;
namespace {
const char *usage =
    R"(sysid [options] model.xml train.csv test.csv [test2.csv ...]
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
)";
}
int main(int argc, char **argv) try {
  Options o;
  Settings cfg;
  vector<string> paths, additional;
  string config, output = ".";
  for (int i = 1; i < argc; i++) {
    string key = argv[i];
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
    if (key == "--params")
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
  if (paths.size() < 3 || cfg.translation == 0 ||
      (o.solver != "lm" && o.solver != "de" && o.solver != "hybrid"))
    throw runtime_error(usage);
  char error[2048] = {};
  Model model(mj_loadXML(paths[0].c_str(), nullptr, error, sizeof error),
              mj_deleteModel);
  auto m = model.get();
  if (!m)
    throw runtime_error(error);
  if (!m->nv || m->nmocap)
    throw runtime_error("need movable joints and no external mocap inputs");
  Spec spec = parameters(m, config);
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
    (fitting ? train : test).push_back(readTrace(path, m));
  };
  load(paths[1], true);
  for (auto &path : additional)
    load(path, true);
  for (size_t i = 2; i < paths.size(); i++)
    load(paths[i], false);
  auto p =
      optimize([&](const Vec &x) { return simulate(m, spec, x, train, cfg); },
               start, bounds, o);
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
  cout << '\n' << setprecision(10);
  for (auto records : {&train, &test})
    for (auto &t : *records) {
      auto a = measure(m, {}, {}, t, cfg.translation),
           b = measure(m, spec, p, t, cfg.translation);
      cout << quotedCSV(t.path) << ',' << a.q << ',' << b.q << ',';
      if (a.q > 0)
        cout << 100 * (1 - b.q / a.q);
      cout << (records == &train ? ",train" : ",test");
      if (angular)
        cout << ',' << a.angle << ',' << b.angle << ',' << a.angularVelocity
             << ',' << b.angularVelocity;
      if (linear)
        cout << ',' << a.position << ',' << b.position << ','
             << a.linearVelocity << ',' << b.linearVelocity;
      cout << '\n';
    }
  filesystem::create_directories(output);
  filesystem::current_path(output);
  save(m, spec, p);
  return 0;
} catch (const exception &e) {
  cerr << "sysid: " << e.what() << '\n';
  return 1;
}
