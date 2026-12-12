#include "model.hpp"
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
Recording readTrace(const string &path, const mjModel *m) {
  ifstream f(path);
  Recording t{path, {}, 1};
  double dt = m->opt.timestep;
  for (string line; getline(f, line);) {
    auto where = path + ":" + to_string(t.rows.size() + 1);
    istringstream in(line);
    Vec row(1 + m->nq + m->nv + m->nu + m->na);
    for (size_t k = 0; k < row.size(); k++) {
      char comma;
      if ((k && (!(in >> comma) || comma != ',')) || !(in >> row[k]) ||
          !isfinite(row[k]))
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
  return t;
}

namespace {
struct Simulation {
  Model model;
  Data data;
  Simulation(const mjModel *base, const Spec &spec, const Vec &p)
      : model(mj_copyModel(nullptr, base), mj_deleteModel),
        data(mj_makeData(model.get()), mj_deleteData) {
    applyParams(model.get(), spec, p);
    mj_setConst(model.get(), data.get());
  }
  // A window spans N transitions. Its last prediction is scored before the
  // next window restarts from that observation. Test traces never restart.
  template <typename Observe>
  bool run(const Recording &t, int window, Observe observe) {
    auto m = model.get();
    auto d = data.get();
    Vec diff(m->nv);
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
      if (i + 1 == t.rows.size())
        break;
      if (!i || (window && i % window == 0)) {
        mj_resetData(m, d);
        d->time = t.rows[i][0];
        copy_n(q, m->nq, d->qpos);
        copy_n(v, m->nv, d->qvel);
        if (m->na)
          copy_n(u + m->nu, m->na, d->act);
      }
      if (m->nu)
        copy_n(u, m->nu, d->ctrl);
      for (int step = 0; step < t.substeps; step++) {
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
  Simulation sim(base, spec, p);
  Vec r, weight(base->nv, 1);
  size_t frames = 0;
  for (auto &t : trials)
    frames += t.rows.size() - 1;
  r.reserve(frames * base->nv * (cfg.velocity > 0 ? 2 : 1));
  for (int k = 0; k < base->nv; k++)
    if (hasLinear(base, k))
      weight[k] = cfg.translation;
  for (const auto &t : trials) {
    if (!sim.run(t, cfg.window, [&](int k, double dq, double dv) {
          r.push_back(dq * weight[k]);
          if (cfg.velocity > 0)
            r.push_back(dv * weight[k] * cfg.velocity);
        }))
      return {};
  }
  return r;
}
Error measure(const mjModel *base, const Spec &spec, const Vec &p,
              const Recording &t, double translation) {
  Simulation sim(base, spec, p);
  Error e;
  size_t linear = 0, angular = 0;
  for (int k = 0; k < base->nv; k++)
    hasLinear(base, k) ? ++linear : ++angular;
  if (!sim.run(t, 0, [&](int k, double dq, double dv) {
        if (hasLinear(base, k)) {
          e.position += dq * dq;
          e.linearVelocity += dv * dv;
        } else {
          e.angle += dq * dq;
          e.angularVelocity += dv * dv;
        }
      }))
    throw runtime_error("unstable open-loop replay: " + t.path);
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
