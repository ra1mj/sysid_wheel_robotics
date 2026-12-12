#pragma once
#include "../power/battery/model.hpp"
#include "../power/motor/model.hpp"
#include "model.hpp"
#include <ostream>

namespace sid {
struct Drive {
  std::string name, mode;
  motor::Model motor;
  int joint, dof;
  double limit, efficiency, regen, derate, cutoff, lag, dampingTemp,
      frictionTemp;
};
struct Power {
  std::vector<std::string> inputs;
  battery::Model pack;
  double ampHours, capacity, cooling, auxiliary;
  std::vector<Drive> drives;
  static Power load(const std::string &, const mjModel *);
  void save(const std::string &) const;
  Power fitted(const Spec &, const Vec &) const;
  double initial(const std::string &, int) const;
};
// Extended samples: ambient, SOC, pack T, polarization V, winding temperatures,
// case temperatures, measured bus voltage and pack current. Missing values
// are allowed except for ambient and the initial state of a rollout.
int extraColumns(const mjModel *);
void validatePowerSample(const Vec &, const mjModel *, const Power &, bool,
                         const std::string &);
struct Metric {
  double sum = 0;
  int count = 0;
  void add(double x, double y) {
    if (std::isfinite(y)) {
      sum += (x - y) * (x - y);
      count++;
    }
  }
};
struct Energy {
  Metric iq, voltage, current, packTemp, windingTemp, caseTemp, power;
  double observedJoules = 0;
  double drawn = 0, recovered = 0, mechanical = 0, copper = 0, driveLoss = 0,
         packHeat = 0;
  double minV = INFINITY, peakA = 0, peakWinding = -INFINITY;
  double endSoc = 0, endBatteryT = 0;
  bool extrapolated = false;
};
struct PowerStep {
  double voltage = 0, current = 0;
};
class Bus {
  struct Axis {
    double gear, gain, bias[3], damping, friction;
    double winding, housing, k, r, speed, request, maxCurrent, current;
  };
  Power cfg;
  std::vector<Axis> axes;
  double soc = 0, temperature = 0, vp = 0;
  double demand(double voltage);

public:
  Bus(Power, mjModel *);
  void reset(const double *);
  double axisCurrent(size_t j) const { return axes.at(j).current; }
  bool step(mjModel *, mjData *, const double *, PowerStep *, Energy *,
            std::ostream *);
  void header(std::ostream &) const;
  void temperatures(const double *, Vec *, Energy *, double) const;
};
} // namespace sid
