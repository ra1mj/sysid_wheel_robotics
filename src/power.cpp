#include "power.hpp"
#include "../common/csv.hpp"
#include "bus_root.hpp"
#include <algorithm>
#include <cmath>
#include <utility>

namespace sid {
using namespace std;

Bus::Bus(Power power, mjModel *m) : cfg(std::move(power)), axes(m->nu) {
  for (size_t i = 0; i < axes.size(); i++) {
    auto &a = axes[i];
    auto &d = cfg.drives[i];
    a.damping = m->dof_damping[d.dof];
    a.friction = m->dof_frictionloss[d.dof];
    a.gear = m->actuator_gear[6 * i];
    auto &gain = m->actuator_gainprm[i * mjNGAIN];
    a.gain = gain;
    auto bias = m->actuator_biasprm + i * mjNBIAS;
    if (m->actuator_biastype[i] == mjBIAS_AFFINE)
      copy_n(bias, 3, a.bias);
    // Retain MuJoCo's transmission and filter state. The electrical model
    // supplies motor torque as a zero-order hold for one physics timestep.
    gain = 0;
    fill_n(bias, 3, 0);
    m->actuator_biastype[i] = mjBIAS_AFFINE;
  }
}
void Bus::reset(const double *x) {
  soc = x[1];
  temperature = x[2];
  vp = x[3];
  for (size_t i = 0; i < axes.size(); i++) {
    axes[i].winding = x[4 + i];
    axes[i].housing = x[4 + axes.size() + i];
  }
}
// For a proposed common bus voltage, enforce both voltage and current
// limits. Negative electrical input goes through the regeneration branch.
double Bus::demand(double voltage) {
  double power = cfg.auxiliary;
  for (size_t i = 0; i < axes.size(); i++) {
    auto &a = axes[i];
    const auto &d = cfg.drives[i];
    double emf = a.k * a.speed;
    double v = d.mode == "duty"
                   ? a.request * voltage
                   : clamp(emf + a.r * a.request, -voltage, voltage);
    a.current = clamp((v - emf) / a.r, -a.maxCurrent, a.maxCurrent);
    double input = (emf + a.r * a.current) * a.current;
    power += input >= 0 ? input / d.efficiency : input * d.regen;
  }
  return power;
}
void Bus::header(ostream &out) const {
  out << "time,ambient_C,soc,pack_C,polarization_V,ocv_V,bus_V,bus_A,pack_W,"
         "aux_W,pack_heat_W";
  for (size_t i = 0; i < axes.size(); i++)
    for (auto key : {"winding_C", "case_C", "speed_rad_s", "current_A",
                     "limit_A", "torque_Nm", "shaft_W", "copper_W",
                     "drive_loss_W", "damping", "frictionloss"})
      out << ",m" << i << "_" << key;
  out << '\n';
}
// Compare temperatures at the end of the interval, electrical readings
// at the first physics step. Missing telemetry contributes no residual.
void Bus::observe(const double *x, Vec *train, Energy *energy,
                  const Settings &s, const Vec *iq, double interval) const {
  auto add = [&](double value, double measured, Metric Energy::*field,
                 double weight) {
    if (!isfinite(measured))
      return;
    if (energy)
      (energy->*field).add(value, measured);
    if (train && weight)
      train->push_back(weight * (value - measured));
  };
  if (interval == 0) {
    add(temperature, x[2], &Energy::packTemp, s.thermal);
    for (size_t j = 0; j < axes.size(); ++j) {
      add(axes[j].winding, x[4 + j], &Energy::windingTemp, s.thermal);
      add(axes[j].housing, x[4 + axes.size() + j], &Energy::caseTemp,
          s.thermal);
    }
    return;
  }
  if (iq)
    for (size_t j = 0; j < axes.size(); j++)
      add(axes[j].current, (*iq)[j], &Energy::iq, s.iqWeight);
  double v = x[4 + 2 * axes.size()], i = x[5 + 2 * axes.size()];
  add(voltage, v, &Energy::voltage, s.volts);
  add(current, i, &Energy::current, s.amps);
  add(voltage * current, v * i, &Energy::power, s.watts);
  if (energy && isfinite(v * i))
    energy->observedJoules += v * i * interval;
}
bool Bus::step(mjModel *m, mjData *data, double ambient, Energy *energy,
               ostream *out) {
  double dt = m->opt.timestep;
  double ocv = cfg.pack.openCircuit(soc, temperature);
  double e = ocv - vp, r = cfg.pack.resistance(soc, temperature);
  if (!(ocv > 0 && e > 0 && r > 0))
    return false;
  // We use the high-voltage equilibrium. Refuse an infeasible overspeed
  // rather than silently delivering torque beyond the available voltage.
  double low = 0, regenBound = 0;
  points.clear();
  for (size_t i = 0; i < axes.size(); i++) {
    auto &a = axes[i];
    const auto &d = cfg.drives[i];
    a.r = d.motor.resistance(a.winding);
    a.k = d.motor.constant(a.winding);
    if (!(a.r > 0 && a.k > 0))
      return false;
    a.speed = a.gear * data->qvel[d.dof];
    a.maxCurrent =
        d.limit * clamp((d.cutoff - a.winding) / (d.cutoff - d.derate), 0., 1.);
    if (m->actuator_forcelimited[i])
      a.maxCurrent = min(a.maxCurrent, m->actuator_forcerange[2 * i + 1] / a.k);
    low = max(low, abs(a.speed * a.k) - a.r * a.maxCurrent);
    a.request = data->ctrl[i];
    if (d.mode == "servo") {
      if (m->actuator_actadr[i] >= 0)
        a.request = data->act[m->actuator_actadr[i]];
      else if (m->actuator_ctrllimited[i] &&
               !(m->opt.disableflags & mjDSBL_CLAMPCTRL))
        a.request = clamp(a.request, m->actuator_ctrlrange[2 * i],
                          m->actuator_ctrlrange[2 * i + 1]);
      double pos = a.gear * data->qpos[m->jnt_qposadr[d.joint]];
      // Servo output is nominal torque. The current controller uses nominal
      // K, so elevated winding temperature can reduce realized torque.
      a.request = (a.gain * a.request + a.bias[0] + a.bias[1] * pos +
                   a.bias[2] * a.speed) /
                  d.motor.k25;
    }
    // Between current clamp, voltage clamp and regeneration transitions,
    // electrical input power is quadratic, affine or constant in bus voltage.
    double emf = a.k * a.speed;
    regenBound += d.regen * emf * emf / (4 * a.r);
    for (double iLimit : {-a.maxCurrent, 0., a.maxCurrent}) {
      double terminal = emf + iLimit * a.r;
      if (d.mode != "duty")
        points.push_back(abs(terminal));
      else if (a.request != 0)
        points.push_back(terminal / a.request);
    }
    if (d.mode != "duty")
      points.push_back(abs(emf + a.r * a.request));
  }
  auto balance = [&](double v) { return v * (e - v) - r * demand(v); };
  // A generating motor can return at most EMF²/(4R). Extend the upper
  // bound slightly to avoid rejecting a root at the theoretical maximum.
  double high = (e + hypot(e, 2 * sqrt(r * regenBound))) * .5 * (1 + 1e-10);
  if (low > high || !isfinite(high))
    return false;
  double v = highRoot(low, high, std::move(points), balance);
  if (!(v > 0))
    return false;
  double power = demand(v), amp = power / v;
  if (!isfinite(amp) || abs(v - e + r * amp) > 1e-7 * max(1., e))
    return false;
  double heat = r * amp * amp + (cfg.pack.rp > 0 ? vp * vp / cfg.pack.rp : 0);
  voltage = v;
  current = amp;
  if (energy) {
    energy->drawn += max(0., power) * dt;
    energy->recovered += max(0., -power) * dt;
    energy->minV = min(energy->minV, v);
    energy->peakA = max(energy->peakA, abs(amp));
    energy->packHeat += heat * dt;
    energy->extrapolated |= !cfg.pack.covers(soc, temperature);
  }
  if (out)
    csv::write<15>(*out, ',', data->time, ambient, soc, temperature, vp, ocv, v,
                   amp, power, cfg.auxiliary, heat);
  for (size_t i = 0; i < axes.size(); i++) {
    auto &a = axes[i];
    const auto &d = cfg.drives[i];
    double torque = a.k * a.current, shaft = torque * a.speed,
           cu = a.current * a.current * a.r;
    double input = shaft + cu;
    double loss = input * (input >= 0 ? 1 / d.efficiency - 1 : d.regen - 1);
    m->actuator_biasprm[i * mjNBIAS] = torque;
    auto &b = m->dof_damping[d.dof];
    auto &f = m->dof_frictionloss[d.dof];
    b = a.damping * exp(d.dampingTemp * (a.housing - 25));
    f = a.friction * exp(d.frictionTemp * (a.housing - 25));
    if (!isfinite(b) || !isfinite(f) || !isfinite(loss))
      return false;

    if (energy) {
      energy->mechanical += shaft * dt;
      energy->copper += cu * dt;
      energy->driveLoss += loss * dt;
      energy->peakWinding = max(energy->peakWinding, a.winding);
    }
    if (out)
      csv::write<15>(*out, i + 1 == axes.size() ? '\n' : ',', a.winding,
                     a.housing, a.speed, a.current, a.maxCurrent, torque, shaft,
                     cu, loss, b, f);
    a.housing += -expm1(-dt / d.lag) * (a.winding - a.housing);
    a.winding = d.motor.advance(a.winding, ambient, a.current, dt);
    if (!isfinite(a.winding))
      return false;
    if (energy)
      energy->peakWinding = max(energy->peakWinding, a.winding);
  }
  temperature += -expm1(-cfg.cooling * dt / cfg.capacity) *
                 (ambient + heat / cfg.cooling - temperature);
  vp = cfg.pack.polarize(vp, amp, dt);
  soc -= amp * dt / (3600 * cfg.ampHours);
  if (energy) {
    energy->endBatteryT = temperature;
    energy->endSoc = soc;
  }
  return soc >= 0 && soc <= 1 && isfinite(temperature) && isfinite(vp);
}
} // namespace sid
