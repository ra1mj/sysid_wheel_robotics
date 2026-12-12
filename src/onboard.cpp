#include "../onboard/log.hpp"
#include "power.hpp"
#include <cmath>
#include <iostream>
#include <set>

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
  vector<string> names;
  set<int> driven;
  bool inferSpeed = false, assumeActivation = false;
  for (int j = 0; j < m->njnt; j++) {
    names.push_back(object(m, mjOBJ_JOINT, j));
    inferSpeed |= !raw.has("v:" + names.back());
  }
  for (int k = 0; k < m->nu; k++) {
    if (!driven.insert(axes[k].joint).second)
      throw runtime_error(
          "one actuator per driven joint required in onboard mode");
    if (m->actuator_actnum[k]) {
      auto dyn = m->actuator_dyntype[k];
      if (m->actuator_actnum[k] != 1 ||
          (dyn != mjDYN_FILTER && dyn != mjDYN_FILTEREXACT))
        throw runtime_error("unsupported activation state for onboard mode");
      assumeActivation |= !raw.has("act:" + axes[k].name);
    }
  }
  if ((inferSpeed || assumeActivation) && !cfg.fromRest)
    throw runtime_error(path + ": use --from-rest for initially stationary "
                               "recordings or supply v: and act: channels");
  if (inferSpeed)
    cerr << path
         << ": missing rates start at zero and use backward encoder "
            "differences thereafter\n";
  if (assumeActivation)
    cerr << path
         << ": omitted actuator filters start at zero and continue across "
            "windows\n";
  Recording t{path, {}, 1};
  auto base = 1 + m->nq + m->nv + m->nu + m->na;
  size_t defaults = 0;
  for (size_t i = 0; i < raw.rows.size(); i++) {
    Vec row(base + (cfg.power ? extraColumns(m) : 0), NAN);
    row[0] = raw.at(i, "time");
    double dt = i ? row[0] - t.rows.back()[0] : 0;
    if (i == 1 && dt / m->opt.timestep < 10001)
      t.substeps = int(round(dt / m->opt.timestep));
    if (i && (t.substeps < 1 || abs(dt - t.substeps * m->opt.timestep) >
                                    .01 * t.substeps * m->opt.timestep))
      throw runtime_error(
          path +
          ": need uniform samples at an integer multiple of simulation step");
    auto q = row.data() + 1, v = q + m->nq, u = v + m->nv, act = u + m->nu;
    for (int j = 0; j < m->njnt; j++) {
      q[j] = raw.at(i, "q:" + names[j]);
      string key = "v:" + names[j];
      v[j] = raw.has(key) ? raw.at(i, key)
                          : (i ? (q[j] - t.rows.back()[1 + j]) / dt : 0.);
    }
    for (int k = 0; k < m->nu; k++) {
      auto &a = axes[k];
      if (a.kt) {
        double factor =
            a.beta ? 1 + a.beta * (raw.at(i, "temp:" + a.name) - 25) : 1;
        u[k] = raw.at(i, "iq:" + a.name) * a.kt * factor;
        if (!(factor > 0) || !isfinite(u[k]) ||
            (m->actuator_ctrllimited[k] &&
             (u[k] < m->actuator_ctrlrange[2 * k] ||
              u[k] > m->actuator_ctrlrange[2 * k + 1])))
          throw runtime_error("invalid or clipped current-derived torque for " +
                              a.name);
      } else
        u[k] = raw.at(i, "u:" + a.name);
      if (m->actuator_actadr[k] >= 0) {
        auto key = "act:" + a.name;
        act[m->actuator_actadr[k]] =
            raw.has(key) ? raw.at(i, key) : (i ? NAN : 0.);
      }
    }
    if (cfg.power) {
      auto x = act + m->na;
      auto fill = [&](const string &key, double fallback) {
        auto value = raw.get(i, key);
        if (!isfinite(value) && isfinite(fallback)) {
          defaults++;
          return fallback;
        }
        return value;
      };
      x[0] = fill("ambient_C", cfg.cold);
      x[1] = fill("soc", i ? NAN : cfg.soc);
      x[2] = fill("pack_C", i ? NAN : cfg.cold);
      x[3] = fill("polarization_V",
                  !i && (isfinite(cfg.cold) || cfg.power->pack.rp == 0) ? 0.
                                                                        : NAN);
      Vec current(m->nu);
      for (int k = 0; k < m->nu; k++) {
        x[4 + k] = fill("winding:" + axes[k].name, i ? NAN : cfg.cold);
        x[4 + m->nu + k] = fill("case:" + axes[k].name, i ? NAN : cfg.cold);
        current[k] = raw.get(i, "iq:" + axes[k].name);
      }
      x[4 + 2 * m->nu] = raw.get(i, "bus_V");
      x[5 + 2 * m->nu] = raw.get(i, "bus_A");
      validatePowerSample(row, m, *cfg.power, !i,
                          path + ":" + to_string(i + 2));
      t.currents.push_back(std::move(current));
    }
    t.rows.push_back(std::move(row));
  }
  if (defaults)
    cerr << path
         << ": initial/ambient defaults used. Inferred temperatures are "
            "predictions, not measurements.\n";
  return t;
}
} // namespace sid
