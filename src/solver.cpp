#include "solver.hpp"
#include <algorithm>
#include <cmath>
#include <future>
#include <iostream>
#include <limits>
#include <numeric>
#include <random>
#include <stdexcept>
namespace sid {
using namespace std;
namespace {
double dot(const Vec &x, const Vec &y) {
  return inner_product(x.begin(), x.end(), y.begin(), 0.0);
}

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
Vec evolve(const Evaluate &eval, const Vec &start, const vector<Bound> &bounds,
           const Options &o) {
  mt19937 rng(o.seed);
  uniform_real_distribution<double> unit;
  uniform_int_distribution<int> parent(0, o.population - 1);
  uniform_int_distribution<size_t> component(0, start.size() - 1);
  auto draw = [&](size_t j) {
    return bounds[j].low + unit(rng) * (bounds[j].high - bounds[j].low);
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
        next[i][j] = x < bounds[j].low || x > bounds[j].high ? draw(j) : x;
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

// Diagonal equilibration keeps the normal matrix well scaled when the
// parameters have different units. Factor once per damping trial.
struct Normal {
  Matrix a;
  Vec b, scale;
  Normal(Matrix &j, Vec r, double delta)
      : a(j.size(), Vec(j.size())), b(j.size()), scale(j.size()) {
    if (delta > 0)
      for (size_t k = 0; k < r.size(); k++) {
        if (abs(r[k]) <= delta)
          continue;
        double weight = sqrt(delta / abs(r[k]));
        r[k] *= weight;
        for (auto &col : j)
          col[k] *= weight;
      }
    for (size_t i = 0; i < j.size(); i++) {
      double length = sqrt(dot(j[i], j[i]));
      if (!isfinite(length))
        throw runtime_error("nonfinite Jacobian");
      scale[i] = length > 1e-14 ? 1 / length : 0;
      for (double &x : j[i])
        x *= scale[i];
      for (size_t k = 0; k <= i; k++)
        a[i][k] = a[k][i] = dot(j[i], j[k]);
      b[i] = -dot(j[i], r);
    }
  }
  Vec solve(double damping) const {
    Matrix m = a;
    Vec x = b;
    for (size_t i = 0; i < x.size(); i++) {
      m[i][i] += damping;
      for (size_t k = i + 1; k < x.size(); k++) {
        double c = m[k][i] / m[i][i];
        for (size_t l = i + 1; l < x.size(); l++)
          m[k][l] -= c * m[i][l];
        x[k] -= c * x[i];
      }
    }
    for (size_t i = x.size(); i-- > 0;) {
      for (size_t k = i + 1; k < x.size(); k++)
        x[i] -= m[i][k] * x[k];
      x[i] /= m[i][i];
    }
    for (size_t i = 0; i < x.size(); i++)
      x[i] *= scale[i];
    return x;
  }
  // Pivoted elimination of the undamped correlation matrix. This diagnostic
  // checks local sensitivity, not global identifiability.
  size_t rank() const {
    Matrix m = a;
    size_t row = 0;
    for (size_t i = 0; i < m.size(); i++) {
      size_t p = row;
      for (size_t j = row + 1; j < m.size(); j++)
        if (abs(m[j][i]) > abs(m[p][i]))
          p = j;
      if (abs(m[p][i]) < 1e-9)
        continue;
      swap(m[row], m[p]);
      for (size_t j = row + 1; j < m.size(); j++) {
        double c = m[j][i] / m[row][i];
        for (size_t k = i; k < m.size(); k++)
          m[j][k] -= c * m[row][k];
      }
      row++;
    }
    return row;
  }
};

Matrix jacobian(const Evaluate &eval, const Vec &p, const Vec &r,
                const vector<Bound> &bounds, int threads) {
  Matrix j(p.size());
  parallel(p.size(), threads, [&](size_t i) {
    auto b = bounds[i];
    double h = min(b.difference, (b.high - b.low) / 2);
    if (p[i] + h > b.high)
      h = -h;
    for (double step : {h, -h}) {
      Vec q = p;
      q[i] += step;
      if (q[i] < b.low || q[i] > b.high || q[i] == p[i])
        continue;
      auto v = eval(q);
      if (v.empty())
        continue;
      for (size_t k = 0; k < r.size(); k++)
        v[k] = (v[k] - r[k]) / step;
      j[i] = std::move(v);
      return;
    }
    throw runtime_error("no valid finite difference at index " + to_string(i));
  });
  return j;
}
} // namespace

Vec optimize(const Evaluate &eval, Vec p, const vector<Bound> &bounds,
             const Options &o) {
  if (o.solver != "lm")
    p = evolve(eval, p, bounds, o);
  auto r = eval(p);
  double f = cost(r, o.huber), lambda = .01;
  if (!isfinite(f))
    throw runtime_error("unstable initial trajectory");
  int steps = o.solver == "de" ? 0 : o.iterations;
  for (int iter = 0; iter < steps; iter++) {
    auto j = jacobian(eval, p, r, bounds, o.threads);
    Normal normal(j, r, o.huber);
    bool accepted = false;
    double previous = f;
    for (int trial = 0; trial < 10; trial++) {
      Vec dx = normal.solve(lambda), q = p;
      for (size_t i = 0; i < p.size(); i++)
        q[i] = clamp(p[i] + dx[i], bounds[i].low, bounds[i].high);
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
    if (!accepted || sqrt(previous) - sqrt(f) < 1e-10)
      break;
  }
  if (steps) {
    auto j = jacobian(eval, p, r, bounds, o.threads);
    auto rank = Normal(j, r, o.huber).rank();
    cerr << "local sensitivity rank " << rank << "/" << p.size() << '\n';
    if (!rank)
      throw runtime_error("no measurable sensitivity, check excitation and "
                          "selected parameters");
    if (rank < p.size())
      cerr << "warning: rank deficient, individual parameters may be "
              "ambiguous\n";
  }
  return p;
}
} // namespace sid
