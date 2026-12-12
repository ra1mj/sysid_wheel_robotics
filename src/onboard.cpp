#include "../onboard/log.hpp"
#include "power.hpp"
#include <cmath>
#include <iostream>
#include <set>
#include <sstream>

namespace sid {
using namespace std;
namespace {
string object(const mjModel *m, mjtObj kind, int index) {
  const char *name = mj_id2name(m, kind, index);
  if (!name)
    throw runtime_error("onboard logs require named joints and actuators");
  return name;
}
struct Axis {
  string name;
  int joint;
  double kt = 0, beta = 0;
};
vector<Axis> mapping(const mjModel *m, const string &path) {
  vector<Axis> a(m->nu);
  for (int k = 0; k < m->nu; k++) {
    if (m->actuator_trntype[k] != mjTRN_JOINT)
      throw runtime_error("onboard requires joint transmissions");
    auto j = m->actuator_trnid[k * 2];
    a[k] = {object(m, mjOBJ_JOINT, j), j};
    if (!path.empty() &&
        (m->jnt_type[j] != mjJNT_HINGE ||
         m->actuator_dyntype[k] != mjDYN_NONE ||
         m->actuator_gaintype[k] != mjGAIN_FIXED ||
         m->actuator_gainprm[mjNGAIN * k] != 1 ||
         m->actuator_biastype[k] != mjBIAS_NONE || m->actuator_delay[k] != 0))
      throw runtime_error(
          "--iq-map needs direct torque motors without feedback or filters");
  }
  if (path.empty())
    return a;
  ifstream f(path);
  if (!f)
    throw runtime_error("cannot read " + path);
  for (string line; getline(f, line);) {
    istringstream in(line.substr(0, line.find('#')));
    string name, extra;
    if (!(in >> name))
      continue;
    int k = mj_name2id(m, mjOBJ_ACTUATOR, name.c_str());
    if (k < 0 || a[k].kt != 0 || !(in >> a[k].kt >> a[k].beta) || in >> extra ||
        a[k].kt <= 0)
      throw runtime_error("expected unique actuator name, positive K25 and "
                          "temperature slope: " +
                          line);
  }
  for (auto &axis : a)
    if (axis.kt == 0)
      throw runtime_error("missing current calibration for " + axis.name);
  return a;
}
} // namespace
Recording onboardTrace(const string &path, const mjModel *m,
                       const Settings &cfg) {
  if (!m->nu || m->nq != m->nv)
    throw runtime_error("onboard mode needs scalar joints with a known base");
  onboard::Log raw(path);
  auto axes = mapping(m, cfg.iqMap);
  // Resolve column names once per log, not once per sample.
  Recording t{path, {}, 1};
  size_t v = 1 + m->nq, u = v + m->nv, act = u + m->nu, base = act + m->na;
  t.rows.assign(raw.rows.size(),
                Vec(base + (cfg.power ? extraColumns(m) : 0), NAN));
  auto copyColumn = [&](const string &key, size_t dst, bool required = true) {
    if (!required && !raw.has(key))
      return;
    if (!raw.has(key))
      throw runtime_error(
          path + ": missing " + key +
          " (use --from-rest only for omitted initial speeds/filter states)");
    auto src = raw.columns.at(key);
    for (size_t i = 0; i < t.rows.size(); i++) {
      double value = raw.rows[i][src];
      if (required && !isfinite(value))
        throw runtime_error(path + ":" + to_string(i + 2) + ": missing " + key);
      t.rows[i][dst] = value;
    }
  };
  copyColumn("time", 0);
  bool inferred = false;
  for (int j = 0; j < m->njnt; j++) {
    auto name = object(m, mjOBJ_JOINT, j);
    copyColumn("q:" + name, 1 + j);
    if (raw.has("v:" + name) || !cfg.fromRest)
      copyColumn("v:" + name, v + j);
    else {
      inferred = true;
      t.rows[0][v + j] = 0;
      for (size_t i = 1; i < t.rows.size(); i++) {
        auto &r = t.rows[i];
        auto &prev = t.rows[i - 1];
        r[v + j] = (r[1 + j] - prev[1 + j]) / (r[0] - prev[0]);
      }
    }
  }
  set<int> driven;
  if (cfg.power)
    t.currents.assign(raw.rows.size(), Vec(m->nu, NAN));
  for (int k = 0; k < m->nu; k++) {
    auto &a = axes[k];
    if (!driven.insert(a.joint).second)
      throw runtime_error(
          "one actuator per driven joint required in onboard mode");
    copyColumn((a.kt ? "iq:" : "u:") + a.name, u + k);
    if (a.kt)
      for (size_t i = 0; i < t.rows.size(); i++) {
        double factor =
            a.beta ? 1 + a.beta * (raw.at(i, "temp:" + a.name) - 25) : 1;
        auto &torque = t.rows[i][u + k];
        torque *= a.kt * factor;
        if (!(factor > 0) || !isfinite(torque) ||
            (m->actuator_ctrllimited[k] &&
             (torque < m->actuator_ctrlrange[2 * k] ||
              torque > m->actuator_ctrlrange[2 * k + 1])))
          throw runtime_error("invalid or clipped current-derived torque for " +
                              a.name);
      }
    if (m->actuator_actnum[k]) {
      auto dyn = m->actuator_dyntype[k];
      if (m->actuator_actnum[k] != 1 ||
          (dyn != mjDYN_FILTER && dyn != mjDYN_FILTEREXACT))
        throw runtime_error("unsupported activation state for onboard mode");
      auto slot = act + m->actuator_actadr[k];
      if (raw.has("act:" + a.name) || !cfg.fromRest)
        copyColumn("act:" + a.name, slot);
      else {
        inferred = true;
        t.rows[0][slot] = 0;
      }
    }
    if (cfg.power) {
      copyColumn("winding:" + a.name, base + 4 + k, false);
      copyColumn("case:" + a.name, base + 4 + m->nu + k, false);
      auto col = raw.columns.find("iq:" + a.name);
      if (col != raw.columns.end())
        for (size_t i = 0; i < t.rows.size(); i++)
          t.currents[i][k] = raw.rows[i][col->second];
    }
  }
  if (inferred)
    cerr << path
         << ": omitted speeds and filters start at rest, rates use backward "
            "differences\n";
  if (cfg.power) {
    copyColumn("ambient_C", base, false);
    copyColumn("soc", base + 1, false);
    copyColumn("pack_C", base + 2, false);
    copyColumn("polarization_V", base + 3, false);
    copyColumn("bus_V", base + 4 + 2 * m->nu, false);
    copyColumn("bus_A", base + 5 + 2 * m->nu, false);
    bool defaults = false;
    auto fill = [&](double &v, double fallback) {
      if (!isfinite(v) && isfinite(fallback)) {
        v = fallback;
        defaults = true;
      }
    };
    for (auto &r : t.rows)
      fill(r[base], cfg.cold);
    auto x = t.rows.front().data() + base;
    fill(x[1], cfg.soc);
    fill(x[2], cfg.cold);
    if (isfinite(cfg.cold) || cfg.power->pack.rp == 0)
      fill(x[3], 0);
    for (int i = 0; i < 2 * m->nu; i++)
      fill(x[4 + i], cfg.cold);
    if (defaults)
      cerr << path
           << ": initial/ambient defaults used; inferred temperatures are "
              "predictions\n";
  }
  return t;
}
} // namespace sid
