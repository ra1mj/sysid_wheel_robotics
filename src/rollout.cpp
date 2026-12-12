#include "power.hpp"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>
#include <stdexcept>

namespace sid {
using namespace std;
bool hasLinear(const mjModel *m, int k) {
  int j = m->dof_jntid[k];
  return m->jnt_type[j] == mjJNT_SLIDE ||
         (m->jnt_type[j] == mjJNT_FREE && k - m->jnt_dofadr[j] < 3);
}
Recording readTrace(const string &path, const mjModel *m, const Settings &cfg) {
  if (cfg.onboard)
    return onboardTrace(path, m, cfg);
  ifstream f(path);
  Recording t{path, {}, 1};
  double dt = m->opt.timestep;
  for (string line; getline(f, line);) {
    auto where = path + ":" + to_string(t.rows.size() + 1);
    istringstream in(line);
    size_t original = 1 + m->nq + m->nv + m->nu + m->na;
    Vec row(original + (cfg.power ? extraColumns(m) : 0));
    for (size_t k = 0; k < row.size(); k++) {
      char comma;
      if (k && (!(in >> comma) || comma != ','))
        throw runtime_error(where + " expected " + to_string(row.size()) +
                            " columns");
      in >> ws;
      if (k >= original && in.peek() == '?') {
        in.get();
        row[k] = NAN;
        continue;
      }
      if (!(in >> row[k]) || !isfinite(row[k]))
        throw runtime_error(where + " expected t,qpos,qvel,ctrl[,act] (" +
                            to_string(row.size()) + " columns)");
    }
    string extra;
    if (in >> extra)
      throw runtime_error(where + " extra data");
    if (!t.rows.empty()) {
      double elapsed = row[0] - t.rows.back()[0];
      if (t.rows.size() == 1 && elapsed > 0 && elapsed / dt < 10001)
        t.substeps = int(round(elapsed / dt));
      if (t.substeps < 1 ||
          abs(elapsed - t.substeps * dt) > .01 * t.substeps * dt)
        throw runtime_error(where + " need uniform samples at an integer "
                                    "multiple of the simulation step");
    }
    for (int j = 0; j < m->njnt; j++) {
      int type = m->jnt_type[j];
      if (type != mjJNT_BALL && type != mjJNT_FREE)
        continue;
      double *q =
          row.data() + 1 + m->jnt_qposadr[j] + (type == mjJNT_FREE ? 3 : 0);
      if (abs(mju_norm(q, 4) - 1) > .001)
        throw runtime_error(where + " invalid quaternion");
      mju_normalize4(q);
    }

    t.rows.push_back(std::move(row));
  }
  if (t.rows.size() < 3 || f.bad())
    throw runtime_error("cannot read at least three samples: " + path);
  if (cfg.power)
    for (size_t i = 0; i < t.rows.size(); i++)
      validatePowerSample(
          t.rows[i], m, *cfg.power,
          !i || (i + 1 < t.rows.size() && cfg.window && i % cfg.window == 0),
          path + ":" + to_string(i + 1));
  return t;
}

namespace {
struct Simulation {
  Model model;
  Data data;
  unique_ptr<Bus> bus;
  Simulation(const mjModel *base, const Spec &spec, const Vec &p,
             const Settings &cfg)
      : model(mj_copyModel(nullptr, base), mj_deleteModel),
        data(mj_makeData(model.get()), mj_deleteData) {
    applyParams(model.get(), spec, p);
    mj_setConst(model.get(), data.get());
    if (cfg.power)
      bus = make_unique<Bus>(cfg.power->fitted(spec, p), model.get());
  }
  // A window spans N transitions. Its last prediction is scored before the
  // next window restarts from that observation. Test traces never restart.
  template <typename Observe>
  bool run(const Recording &t, const Settings &cfg, Observe observe,
           Vec *train = nullptr, Energy *energy = nullptr,
           ostream *out = nullptr) {
    const int window = train ? cfg.window : 0;
    if (bus && out)
      bus->header(*out);
    PowerStep sample;
    auto m = model.get();
    auto d = data.get();
    Vec diff(m->nv), previous(m->na);
    for (size_t i = 0; i < t.rows.size(); i++) {
      auto q = t.rows[i].data() + 1, v = q + m->nq, u = v + m->nv;
      if (i) {
        mj_differentiatePos(m, diff.data(), 1, q, d->qpos);
        for (int k = 0; k < m->nv; k++) {
          double dv = d->qvel[k] - v[k];
          if (!isfinite(diff[k]) || !isfinite(dv))
            return false;
          observe(k, diff[k], dv);
        }
      }
      if (i && bus)
        bus->temperatures(u + m->nu + m->na, train, energy, cfg.thermal);
      if (i + 1 == t.rows.size())
        break;
      auto extra = u + m->nu + m->na;
      bool reset = !i || (window && i % window == 0);
      if (reset) {
        // In onboard logs only the mechanical state is reset at a window.
        // Hidden heat and charge states must propagate, never take labels.
        if (bus && (!cfg.onboard || !i))
          bus->reset(extra);
        if (m->na)
          copy_n(d->act, m->na, previous.begin());
        mj_resetData(m, d);
        d->time = t.rows[i][0];
        copy_n(q, m->nq, d->qpos);
        copy_n(v, m->nv, d->qvel);
        for (int a = 0; a < m->na; a++)
          d->act[a] = isfinite(u[m->nu + a]) ? u[m->nu + a] : previous[a];
      }
      if (m->nu)
        copy_n(u, m->nu, d->ctrl);
      for (int step = 0; step < t.substeps; step++) {
        if (bus) {
          bool record =
              !step &&
              (energy || (train && (cfg.volts || cfg.amps || cfg.watts)));
          if (!bus->step(m, d, extra, record ? &sample : nullptr, energy, out))
            return false;
          if (!step && !t.currents.empty()) {
            for (int j = 0; j < m->nu; j++) {
              double measured = t.currents[i][j];
              if (!isfinite(measured))
                continue;
              double actual = bus->axisCurrent(j);
              if (energy)
                energy->iq.add(actual, measured);
              if (train && cfg.iqWeight)
                train->push_back((actual - measured) * cfg.iqWeight);
            }
          }
          if (record && energy) {
            energy->voltage.add(sample.voltage, extra[4 + 2 * m->nu]);
            energy->current.add(sample.current, extra[5 + 2 * m->nu]);
            double measured = extra[4 + 2 * m->nu] * extra[5 + 2 * m->nu];
            if (isfinite(measured)) {
              energy->power.add(sample.current * sample.voltage, measured);
              energy->observedJoules += measured * t.substeps * m->opt.timestep;
            }
          }
          if (record && train) {
            auto add = [&](double value, double measured, double weight) {
              if (weight > 0 && isfinite(measured))
                train->push_back(weight * (value - measured));
            };
            add(sample.voltage, extra[4 + 2 * m->nu], cfg.volts);
            add(sample.current, extra[5 + 2 * m->nu], cfg.amps);
            add(sample.voltage * sample.current,
                extra[4 + 2 * m->nu] * extra[5 + 2 * m->nu], cfg.watts);
          }
        }
        mj_step(m, d);
        for (auto &w : d->warning)
          if (w.number)
            return false;
      }
    }
    return true;
  }
};
} // namespace
Vec simulate(const mjModel *base, const Spec &spec, const Vec &p,
             const vector<Recording> &trials, const Settings &cfg) {
  Simulation sim(base, spec, p, cfg);
  Vec r, weight(base->nv, 1);
  size_t frames = 0;
  for (auto &t : trials)
    frames += t.rows.size() - 1;
  r.reserve(frames * base->nv * (cfg.velocity > 0 ? 2 : 1));
  for (int k = 0; k < base->nv; k++)
    if (hasLinear(base, k))
      weight[k] = cfg.translation;
  for (const auto &t : trials) {
    if (!sim.run(
            t, cfg,
            [&](int k, double dq, double dv) {
              r.push_back(dq * weight[k]);
              if (cfg.velocity > 0)
                r.push_back(dv * weight[k] * cfg.velocity);
            },
            &r))
      return {};
  }
  return r;
}
Error measure(const mjModel *base, const Spec &spec, const Vec &p,
              const Recording &t, const Settings &cfg, Energy *energy,
              ostream *out) {
  double translation = cfg.translation;
  Simulation sim(base, spec, p, cfg);
  Error e;
  size_t linear = 0, angular = 0;
  for (int k = 0; k < base->nv; k++)
    hasLinear(base, k) ? ++linear : ++angular;
  if (!sim.run(
          t, cfg,
          [&](int k, double dq, double dv) {
            if (hasLinear(base, k)) {
              e.position += dq * dq;
              e.linearVelocity += dv * dv;
            } else {
              e.angle += dq * dq;
              e.angularVelocity += dv * dv;
            }
          },
          nullptr, energy, out))
    throw runtime_error(
        "unstable replay or infeasible electrical operating point: " + t.path);
  // Include the zero residual of the initial measurement for v1 comparability.
  double n = t.rows.size();
  e.q =
      sqrt((e.angle + translation * translation * e.position) / (base->nv * n));
  if (linear) {
    e.position = sqrt(e.position / (linear * n));
    e.linearVelocity = sqrt(e.linearVelocity / (linear * n));
  }
  if (angular) {
    e.angle = sqrt(e.angle / (angular * n));
    e.angularVelocity = sqrt(e.angularVelocity / (angular * n));
  }
  return e;
}
} // namespace sid
