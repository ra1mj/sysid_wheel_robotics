#pragma once
#include "solver.hpp"
#include <cmath>
#include <iosfwd>
#include <memory>
#include <mujoco/mujoco.h>

namespace sid {
using Model = std::unique_ptr<mjModel, decltype(&mj_deleteModel)>;
using Data = std::unique_ptr<mjData, decltype(&mj_deleteData)>;
struct Power;
struct Energy;
struct Parameter {
  std::string type, targets;
  std::vector<int> ids;
  double initial;
  Bound bound;
};
struct Recording {
  std::string path;
  Matrix rows;
  int substeps;
  Matrix currents{};
};
struct Settings {
  double velocity = 0, translation = 1, halfTick = 0;
  int window = 0;
  bool onboard = false, fromRest = false;
  std::string iqMap;
  double cold = NAN, soc = NAN, iqWeight = 0;
  std::shared_ptr<const Power> power;
  double volts = 0, amps = 0, watts = 0, thermal = 0;
};
struct Error {
  double q = 0, angle = 0, position = 0, angularVelocity = 0,
         linearVelocity = 0;
};
using Spec = std::vector<Parameter>;
Recording onboardTrace(const std::string &, const mjModel *, const Settings &);
Recording readTrace(const std::string &, const mjModel *, const Settings &);
Spec parameters(const mjModel *, const std::string &, const Power *);
void applyParams(mjModel *, const Spec &, const Vec &);
Vec optimize(const mjModel *, const Spec &, const std::vector<Recording> &,
             const Settings &, const Options &);
Vec simulate(const mjModel *, const Spec &, const Vec &,
             const std::vector<Recording> &, const Settings &);
Error measure(const mjModel *, const Spec &, const Vec &, const Recording &,
              const Settings &, Energy * = nullptr, std::ostream * = nullptr);
bool hasLinear(const mjModel *, int dof);
std::string quotedCSV(const std::string &);
void save(mjModel *, const Spec &, const Vec &);
} // namespace sid
