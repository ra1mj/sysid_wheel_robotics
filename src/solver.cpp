#include "model.hpp"
#include <algorithm>
#include <cmath>
#include <functional>
#include <future>
#include <iostream>
#include <limits>
#include <numeric>
#include <random>
#include <stdexcept>
namespace sid {
using namespace std;
namespace {
using Evaluate = function<Vec(const Vec &)>;
// Twice the Huber loss, so the quadratic region has the same scale as MSE.
double cost(const Vec &r, double delta) {
  if (r.empty())
    return numeric_limits<double>::infinity();
  double value = 0;
  for (double x : r)
    value += delta > 0 && abs(x) > delta ? delta * (2 * abs(x) - delta) : x * x;
  return isfinite(value) ? value / r.size()
                         : numeric_limits<double>::infinity();
}
template <class Task> void parallel(size_t count, int threads, Task task) {
  vector<future<void>> workers;
  size_t n = min(count, size_t(threads));
  for (size_t j = 0; j < n; j++)
    workers.emplace_back(async(launch::async, [&, j] {
      for (size_t i = j; i < count; i += n)
        task(i);
    }));
  for (auto &w : workers)
    w.get();
}

// DE/rand/1/bin. Generate all random draws on one thread, then evaluate
// independent candidates in parallel against the same parent generation.
Vec evolve(const Evaluate &eval, const Vec &start, const Spec &spec,
           const Options &o) {
  mt19937 rng(o.seed);
  uniform_real_distribution<double> unit;
  uniform_int_distribution<int> parent(0, o.population - 1);
  uniform_int_distribution<size_t> component(0, start.size() - 1);
  auto draw = [&](size_t j) {
    return spec[j].bound.low +
           unit(rng) * (spec[j].bound.high - spec[j].bound.low);
  };
  Matrix pop(o.population, start);
  for (int i = 1; i < o.population; i++)
    for (size_t j = 0; j < start.size(); j++)
      pop[i][j] = draw(j);
  Vec scores(o.population);
  parallel(pop.size(), o.threads,
           [&](size_t i) { scores[i] = cost(eval(pop[i]), o.huber); });
  for (int g = 0; g < o.generations; g++) {
    Matrix next = pop;
    for (int i = 0; i < o.population; i++) {
      int a, b, c;
      do
        a = parent(rng);
      while (a == i);
      do
        b = parent(rng);
      while (b == i || b == a);
      do
        c = parent(rng);
      while (c == i || c == a || c == b);
      size_t forced = component(rng);
      for (size_t j = 0; j < start.size(); j++) {
        if (j != forced && unit(rng) > .85)
          continue;
        double x = pop[a][j] + .7 * (pop[b][j] - pop[c][j]);
        next[i][j] =
            x < spec[j].bound.low || x > spec[j].bound.high ? draw(j) : x;
      }
    }
    parallel(next.size(), o.threads, [&](size_t i) {
      double f = cost(eval(next[i]), o.huber);
      if (f < scores[i]) {
        scores[i] = f;
        pop[i] = std::move(next[i]);
      }
    });
  }
  auto best = min_element(scores.begin(), scores.end());
  if (!isfinite(*best))
    throw runtime_error("no stable DE candidates");
  cerr << "DE best sqrt(loss) " << sqrt(*best) << '\n';
  return pop[best - scores.begin()];
}

// Each group contains parameters affecting one independent kinematic tree.
// One perturbation per group can share a rollout. A dense problem has a
// single group and a residual period of one, including all power models.
using Groups = vector<vector<int>>;
struct Layout {
  Groups blocks{{}};
  vector<int> output{0};
  size_t width;
  Layout(const mjModel *m, const Spec &spec, bool split, int repeat)
      : width(spec.size()) {
    blocks[0].resize(width);
    iota(blocks[0].begin(), blocks[0].end(), 0);
    if (!split || m->ntree < 2 || m->nplugin || m->neq || m->ntendon ||
        m->nflex || m->npair || m->opt.solver != mjSOL_NEWTON ||
        m->opt.disableflags & mjDSBL_ISLAND ||
        m->opt.enableflags & mjENBL_SLEEP || m->opt.noslip_iterations)
      return;
    for (int i = 0; i < m->ngeom; i++)
      if (m->geom_contype[i] || m->geom_conaffinity[i])
        return;
    for (int i = 0; i < m->nu; i++)
      if (m->actuator_trntype[i] != mjTRN_JOINT)
        return;
    Groups trees(m->ntree);
    for (size_t i = 0; i < spec.size(); i++) {
      auto &p = spec[i];
      if (p.ids.size() != 1 || (p.type != "damping" && p.type != "armature" &&
                                p.type != "frictionloss"))
        return;
      trees[m->dof_treeid[p.ids[0]]].push_back(i);
    }
    blocks = std::move(trees);
    output.clear();
    for (int i = 0; i < m->nv; i++)
      output.insert(output.end(), repeat, m->dof_treeid[i]);
    width = 0;
    for (auto &group : blocks)
      width = max(width, group.size());
  }
};

// Build J'WJ and -J'Wr from compressed finite differences. Only the
// lower triangle is needed by MuJoCo's Cholesky routines.
struct Normal {
  int n;
  Vec a, b, scale;
  Normal(const Evaluate &eval, const Vec &p, const Vec &r, const Spec &spec,
         const Options &o, const Layout &layout)
      : n(p.size()), a(p.size() * n), b(n), scale(n) {
    Matrix j(layout.width);
    Vec h(n);
    parallel(j.size(), o.threads, [&](size_t col) {
      for (int sign : {1, -1}) {
        Vec q = p;
        for (auto &group : layout.blocks)
          if (col < group.size()) {
            int i = group[col];
            auto bound = spec[i].bound;
            double step = min(bound.difference, (bound.high - bound.low) / 2);
            h[i] = sign * (p[i] + step > bound.high ? -step : step);
            q[i] += h[i];
            if (q[i] < bound.low || q[i] > bound.high || q[i] == p[i])
              throw runtime_error("invalid finite difference at index " +
                                  to_string(i));
          }
        j[col] = eval(q);
        if (!j[col].empty())
          return;
      }
      throw runtime_error("no stable finite difference");
    });
    Vec row(j.size());
    for (size_t k = 0; k < r.size(); k++) {
      const auto &group =
          layout.blocks[layout.output[k % layout.output.size()]];
      double w = o.huber > 0 && abs(r[k]) > o.huber ? o.huber / abs(r[k]) : 1;
      for (size_t l = 0; l < group.size(); l++) {
        int i = group[l];
        row[l] = (j[l][k] - r[k]) / h[i];
        double v = row[l] * w;
        b[i] -= v * r[k];
        for (size_t t = 0; t <= l; t++)
          a[i * n + group[t]] += v * row[t];
      }
    }
    for (int i = 0; i < n; i++) {
      double length = sqrt(a[i * n + i]);
      if (!isfinite(length))
        throw runtime_error("nonfinite Jacobian");
      scale[i] = length > 1e-14 ? 1 / length : 0;
      b[i] *= scale[i];
      for (int l = 0; l <= i; l++)
        a[i * n + l] *= scale[i] * scale[l];
    }
  }
  Vec solve(double damping) const {
    auto matrix = a;
    for (int i = 0; i < n; i++)
      matrix[i * n + i] += damping;
    if (mju_cholFactor(matrix.data(), n, 0) < n)
      throw runtime_error("singular damped system");
    Vec x(n);
    mju_cholSolve(x.data(), matrix.data(), b.data(), n);
    for (int i = 0; i < n; i++)
      x[i] *= scale[i];
    return x;
  }
};
} // namespace

Vec optimize(const mjModel *m, const Spec &spec, const vector<Recording> &train,
             const Settings &cfg, const Options &o) {
  Evaluate eval = [&](const Vec &x) {
    return simulate(m, spec, x, train, cfg);
  };
  Vec p;
  for (auto &s : spec)
    p.push_back(s.initial);
  if (o.solver != "lm")
    p = evolve(eval, p, spec, o);
  if (o.solver == "de")
    return p;
  Layout layout(m, spec, !o.dense && !cfg.power, cfg.velocity > 0 ? 2 : 1);
  cerr << "finite difference rollouts per Jacobian " << layout.width << '/'
       << p.size() << '\n';
  auto r = eval(p);
  double f = cost(r, o.huber), lambda = .01;
  if (!isfinite(f))
    throw runtime_error("unstable initial trajectory");
  bool converged = false;
  for (int iter = 0;; iter++) {
    Normal normal(eval, p, r, spec, o, layout);
    if (iter == o.iterations || converged) {
      auto rank = mju_cholFactor(normal.a.data(), normal.n, 1e-9);
      cerr << "local sensitivity rank " << rank << "/" << p.size() << '\n';
      if (!rank)
        throw runtime_error("no measurable sensitivity, check excitation and "
                            "selected parameters");
      if (rank < normal.n)
        cerr << "warning: rank deficient, individual parameters may be "
                "ambiguous\n";
      return p;
    }
    bool accepted = false;
    double previous = f;
    for (int trial = 0; trial < 10; trial++) {
      Vec dx = normal.solve(lambda), q = p;
      for (size_t i = 0; i < p.size(); i++)
        q[i] = clamp(p[i] + dx[i], spec[i].bound.low, spec[i].bound.high);
      auto v = eval(q);
      double next = cost(v, o.huber);
      if (next < f) {
        f = next;
        p = std::move(q);
        r = std::move(v);
        lambda = max(1e-8, lambda * .3);
        accepted = true;
        cerr << "LM " << iter + 1 << " sqrt(loss) " << sqrt(f) << '\n';
        break;
      }
      lambda *= 10;
    }
    converged = !accepted || sqrt(previous) - sqrt(f) < 1e-10;
  }
}
} // namespace sid
