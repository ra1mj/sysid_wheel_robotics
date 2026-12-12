#include <algorithm>
#include <cmath>
#include <fstream>
#include <future>
#include <iostream>
#include <memory>
#include <mujoco/mujoco.h>
#include <numeric>
#include <sstream>
#include <stdexcept>
#include <vector>
using namespace std;
using Vec = vector<double>;
using Trace = vector<Vec>;
using Model = unique_ptr<mjModel, decltype(&mj_deleteModel)>;
using Data = unique_ptr<mjData, decltype(&mj_deleteData)>;

Trace readTrace(string path, int n, double dt) {
  ifstream f(path);
  Trace t;
  for (string line; getline(f, line);) {
    replace(line.begin(), line.end(), ',', ' ');
    istringstream in(line);
    Vec row(1 + 3 * n);
    for (double &x : row)
      if (!(in >> x) || !isfinite(x))
        throw runtime_error("bad sample: " + path);
    string extra;
    if (in >> extra ||
        (!t.empty() && abs(row[0] - t.back()[0] - dt) > dt * .01))
      throw runtime_error("check columns or timestep: " + path);
    t.push_back(std::move(row));
  }
  if (t.size() < 3)
    throw runtime_error("missing or short trace: " + path);
  return t;
}
Vec parameters(const mjModel *m) {
  Vec p;
  for (int i = 0; i < m->nv; i++)
    p.insert(p.end(),
             {m->dof_damping[i], m->dof_armature[i], m->dof_frictionloss[i]});
  return p;
}
void applyParams(mjModel *m, mjData *d, const Vec &p) {
  for (int i = 0; i < m->nv; i++) {
    m->dof_damping[i] = p[3 * i];
    m->dof_armature[i] = p[3 * i + 1];
    m->dof_frictionloss[i] = p[3 * i + 2];
  }
  mj_setConst(m, d);
  mj_resetData(m, d);
}
// The measured state seeds the rollout once. Compare q before applying u[k].
Vec residual(const mjModel *base, const Trace &t, const Vec &p) {
  Model m(mj_copyModel(nullptr, base), mj_deleteModel);
  Data d(mj_makeData(m.get()), mj_deleteData);
  applyParams(m.get(), d.get(), p);
  int n = m->nv;
  copy_n(t.front().begin() + 1, n, d->qpos);
  copy_n(t.front().begin() + 1 + n, n, d->qvel);
  Vec r;
  r.reserve(n * t.size());
  for (auto &row : t) {
    for (int j = 0; j < n; j++)
      r.push_back(d->qpos[j] - row[1 + j]);
    copy_n(row.begin() + 1 + 2 * n, n, d->ctrl);
    mj_step(m.get(), d.get());
  }
  for (auto &w : d->warning)
    if (w.number)
      throw runtime_error("simulation warning");
  return r;
}
double dot(const Vec &a, const Vec &b) {
  return inner_product(a.begin(), a.end(), b.begin(), 0.0);
}
double rmse(const Vec &r) { return sqrt(dot(r, r) / r.size()); }

// Solve the positive definite, damped normal equations by elimination.
Vec step(const Trace &J, const Vec &r, double lambda) {
  int n = J.size();
  Trace A(n, Vec(n));
  Vec b(n);
  for (int i = 0; i < n; i++) {
    for (int j = 0; j <= i; j++)
      A[i][j] = A[j][i] = dot(J[i], J[j]);
    A[i][i] += lambda * (A[i][i] + 1e-8);
    b[i] = -dot(J[i], r);
  }
  for (int i = 0; i < n; i++)
    for (int j = i + 1; j < n; j++) {
      double c = A[j][i] / A[i][i];
      for (int k = i; k < n; k++)
        A[j][k] -= c * A[i][k];
      b[j] -= c * b[i];
    }
  for (int i = n - 1; i >= 0; i--) {
    for (int j = i + 1; j < n; j++)
      b[i] -= A[i][j] * b[j];
    b[i] /= A[i][i];
  }
  return b;
}
Vec fit(const mjModel *m, const Trace &t, Vec p) {
  const double lo[] = {.01, .001, .001}, hi[] = {7, 1, 7},
               h[] = {1e-4, 1e-5, 1e-4};
  Vec r = residual(m, t, p);
  double lambda = .01;
  for (int iter = 0; iter < 12; iter++) {
    Trace J(p.size());
    // One independent model and state per finite difference.
    for (size_t start = 0; start < p.size(); start += 8) {
      vector<future<Vec>> jobs;
      for (size_t i = start; i < min(start + 8, p.size()); i++)
        jobs.push_back(async(launch::async, [&, i] {
          Vec q = p;
          q[i] += h[i % 3];
          Vec v = residual(m, t, q);
          for (size_t k = 0; k < v.size(); k++)
            v[k] = (v[k] - r[k]) / h[i % 3];
          return v;
        }));
      for (size_t j = 0; j < jobs.size(); j++)
        J[start + j] = jobs[j].get();
    }
    bool accepted = false;
    for (int trial = 0; trial < 8; trial++) {
      Vec dx = step(J, r, lambda), q = p;
      for (size_t i = 0; i < p.size(); i++)
        q[i] = clamp(p[i] + dx[i], lo[i % 3], hi[i % 3]);
      auto v = residual(m, t, q);
      if (rmse(v) < rmse(r)) {
        double improvement = rmse(r) - rmse(v);
        p = q;
        r = std::move(v);
        lambda = max(1e-7, lambda * .3);
        accepted = true;
        cerr << "iteration " << iter + 1 << " train RMSE " << rmse(r) << '\n';
        if (improvement < 1e-8)
          return p;
        break;
      }
      lambda *= 10;
    }
    if (!accepted)
      break;
  }
  return p;
}
int main(int argc, char **argv) try {
  if (argc < 4)
    throw runtime_error(
        "usage: sysid model.xml train.csv test.csv [more.csv ...]");
  char error[2048] = {};
  Model model(mj_loadXML(argv[1], nullptr, error, sizeof error),
              mj_deleteModel);
  if (!model)
    throw runtime_error(error);
  auto m = model.get();
  int n = m->nv;
  if (!n || m->nq != n || m->nu != n)
    throw runtime_error("need fixed base and one actuator per joint");
  for (int i = 0; i < n; i++)
    if (m->actuator_trntype[i] != mjTRN_JOINT ||
        m->actuator_trnid[2 * i] != i || !mj_id2name(m, mjOBJ_JOINT, i))
      throw runtime_error("use named joints in actuator order");
  auto nominal = parameters(m);
  auto load = [&](int i) { return readTrace(argv[i], n, m->opt.timestep); };
  auto train = load(2);
  auto p = fit(m, train, nominal);
  cout << "trace,initial_rad,fitted_rad,improvement_percent\n";
  for (int i = 2; i < argc; i++) {
    auto t = i == 2 ? train : load(i);
    double a = rmse(residual(m, t, nominal)), b = rmse(residual(m, t, p));
    cout << argv[i] << "," << a << "," << b << ",";
    if (a > 0)
      cout << 100 * (1 - b / a);
    cout << "\n";
  }
  ofstream out("parameters.csv");
  out.exceptions(ios::failbit | ios::badbit);
  out.precision(14);
  out << "joint,damping,armature,frictionloss\n";
  for (int i = 0; i < n; i++)
    out << mj_id2name(m, mjOBJ_JOINT, i) << "," << p[3 * i] << ","
        << p[3 * i + 1] << "," << p[3 * i + 2] << "\n";
  out.close();
  Data d(mj_makeData(m), mj_deleteData);
  applyParams(m, d.get(), p);
  mj_saveModel(m, "fitted.mjb", nullptr, 0);
  return 0;
} catch (const exception &e) {
  cerr << e.what() << "\n";
  return 1;
}
