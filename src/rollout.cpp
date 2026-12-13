#include "../common/csv.hpp"
#include "power.hpp"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <stdexcept>

namespace sid {
using namespace std;
bool hasLinear(const mjModel *m, int k) {
  int j = m->dof_jntid[k];
  return m->jnt_type[j] == mjJNT_SLIDE ||
         (m->jnt_type[j] == mjJNT_FREE && k - m->jnt_dofadr[j] < 3);
}
Recording readTrace(const string &path, const mjModel *m, const Settings &cfg) {
  Recording t =
      cfg.onboard ? onboardTrace(path, m, cfg) : Recording{path, {}, 1};
  if (!cfg.onboard) {
    ifstream f(path);
    for (string line; getline(f, line);) {
      size_t original = 1 + m->nq + m->nv + m->nu + m->na;
      Vec row(original + (cfg.power ? extraColumns(m) : 0));
      csv::Row fields{line};
      try {
        for (size_t k = 0; k < row.size(); k++)
          row[k] = fields.number(k >= original);
        fields.finish();
      } catch (const runtime_error &e) {
        throw runtime_error(path + ":" + to_string(t.rows.size() + 1) +
                            " expected " + to_string(row.size()) +
                            " columns: " + e.what());
      }
      t.rows.push_back(std::move(row));
    }
    if (t.rows.size() < 3 || f.bad())
      throw runtime_error("cannot read at least three samples: " + path);
  }
  double dt = m->opt.timestep;
  for (size_t i = 0; i < t.rows.size(); i++) {
    auto &row = t.rows[i];
    auto where = path + ":" + to_string(i + 1 + cfg.onboard);
    if (i) {
      double elapsed = row[0] - t.rows[i - 1][0];
      if (i == 1 && elapsed > 0 && elapsed / dt < 10001)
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

    if (cfg.power)
      validatePowerSample(row, m, *cfg.power,
                          !i || (!cfg.onboard && i + 1 < t.rows.size() &&
                                 cfg.window && i % cfg.window == 0),
                          where);
  }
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
    if (!model->nplugin && !mjcb_sensor)
      model->opt.disableflags |= mjDSBL_SENSOR;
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
        bus->observe(u + m->nu + m->na, train, energy, cfg);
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
          if (!bus->step(m, d, extra[0], energy, out))
            return false;
          if (!step)
            bus->observe(extra, train, energy, cfg,
                         t.currents.empty() ? nullptr : &t.currents[i],
                         t.substeps * m->opt.timestep);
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
              // Rounded encoders constrain a bin. Keep a weak gradient inside
              // it to break ties. Evaluation always reports the raw error.
              if (cfg.halfTick &&
                  base->jnt_type[base->dof_jntid[k]] == mjJNT_HINGE)
                dq -= .999 * clamp(dq, -cfg.halfTick, cfg.halfTick);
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
