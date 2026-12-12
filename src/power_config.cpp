#include "power.hpp"
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <set>
#include <sstream>
#include <stdexcept>
namespace sid {
using namespace std;
Power Power::load(const string &path, const mjModel *m) {
  ifstream f(path);
  if (!f || !m->nu)
    throw runtime_error("need readable --power and actuators");
  auto root = filesystem::path(path).parent_path();
  Power c{};
  c.inputs.push_back(path);
  c.drives.resize(m->nu);
  bool pack = false;
  set<int> joints;
  for (string line; getline(f, line);) {
    istringstream in(line.substr(0, line.find('#')));
    string type, file, extra;
    if (!(in >> type))
      continue;
    auto bad = runtime_error("invalid power config: " + line);
    if (type == "battery") {
      if (pack ||
          !(in >> file >> c.ampHours >> c.capacity >> c.cooling >>
            c.auxiliary) ||
          c.ampHours <= 0 || c.capacity <= 0 || c.cooling <= 0 ||
          c.auxiliary < 0)
        throw bad;
      c.pack = battery::load((root / file).string());
      pack = true;
    } else if (type == "motor") {
      Drive d{};
      if (!(in >> d.name >> file >> d.mode >> d.limit >> d.efficiency >>
            d.regen >> d.derate >> d.cutoff >> d.lag >> d.dampingTemp >>
            d.frictionTemp) ||
          d.limit <= 0 || d.efficiency <= 0 || d.efficiency > 1 ||
          d.regen < 0 || d.regen > 1 || !(d.derate < d.cutoff) || d.lag <= 0 ||
          (d.mode != "duty" && d.mode != "current" && d.mode != "servo"))
        throw bad;
      int i = mj_name2id(m, mjOBJ_ACTUATOR, d.name.c_str());
      if (i < 0 || !c.drives[i].name.empty() ||
          m->actuator_trntype[i] != mjTRN_JOINT)
        throw bad;
      d.joint = m->actuator_trnid[2 * i];
      d.dof = m->jnt_dofadr[d.joint];
      auto dyn = m->actuator_dyntype[i];
      if (m->jnt_type[d.joint] != mjJNT_HINGE ||
          !joints.insert(d.joint).second || m->actuator_gear[6 * i] == 0 ||
          m->jnt_actfrclimited[d.joint] ||
          m->actuator_gaintype[i] != mjGAIN_FIXED ||
          (m->actuator_biastype[i] != mjBIAS_NONE &&
           m->actuator_biastype[i] != mjBIAS_AFFINE) ||
          m->actuator_actearly[i] || m->actuator_delay[i] > 0 ||
          m->actuator_plugin[i] >= 0 ||
          (dyn != mjDYN_NONE &&
           !(d.mode == "servo" &&
             (dyn == mjDYN_FILTER || dyn == mjDYN_FILTEREXACT))) ||
          (d.mode != "servo" && (m->actuator_biastype[i] != mjBIAS_NONE ||
                                 m->actuator_gainprm[mjNGAIN * i] != 1)) ||
          (m->actuator_forcelimited[i] &&
           (m->actuator_forcerange[2 * i + 1] <= 0 ||
            m->actuator_forcerange[2 * i] !=
                -m->actuator_forcerange[2 * i + 1])))
        throw runtime_error("power requires a unique hinge, fixed gain and "
                            "supported actuation: " +
                            d.name);
      d.motor = motor::load((root / file).string());
      c.drives[i] = d;
    } else
      throw bad;
    c.inputs.push_back((root / file).string());
    if (in >> extra)
      throw bad;
  }
  if (!pack || f.bad() || joints.size() != c.drives.size())
    throw runtime_error("power config requires one battery and every actuator");
  if (m->opt.disableflags & mjDSBL_ACTUATION || m->opt.disableactuator)
    throw runtime_error("disabled actuation is incompatible with --power");
  return c;
}
void Power::save(const string &folder) const {
  filesystem::path root(folder);
  filesystem::create_directories(root);
  battery::save(pack, (root / "battery.csv").string());
  ofstream out(root / "power.txt");
  out.exceptions(ios::failbit | ios::badbit);
  out << setprecision(17) << "battery battery.csv " << ampHours << ' '
      << capacity << ' ' << cooling << ' ' << auxiliary << '\n';
  for (size_t i = 0; i < drives.size(); i++) {
    auto &d = drives[i];
    auto &m = d.motor;
    string name = "motor_" + to_string(i) + ".csv";
    motor::save(m, (root / name).string());
    out << "motor " << d.name << ' ' << name << ' ' << d.mode << ' ' << d.limit
        << ' ' << d.efficiency << ' ' << d.regen << ' ' << d.derate << ' '
        << d.cutoff << ' ' << d.lag << ' ' << d.dampingTemp << ' '
        << d.frictionTemp << '\n';
  }
  out.close();
}
double Power::initial(const string &type, int i) const {
  if (type == "case_lag")
    return drives.at(i).lag;
  if (type == "damping_temp")
    return drives.at(i).dampingTemp;
  if (type == "friction_temp")
    return drives.at(i).frictionTemp;
  return 1;
}
Power Power::fitted(const Spec &spec, const Vec &x) const {
  Power c = *this;
  for (size_t i = 0; i < spec.size(); i++) {
    const auto &p = spec[i];
    for (int j : p.ids) {
      if (p.type == "case_lag")
        c.drives.at(j).lag = x[i];
      if (p.type == "damping_temp")
        c.drives.at(j).dampingTemp = x[i];
      if (p.type == "friction_temp")
        c.drives.at(j).frictionTemp = x[i];
      if (p.type == "r_scale")
        c.drives.at(j).motor.r25 *= x[i];
      if (p.type == "k_scale")
        c.drives.at(j).motor.k25 *= x[i];
      if (p.type == "pack_r_scale") {
        c.pack.r0 *= x[i];
        c.pack.r0_soc *= x[i];
        c.pack.r0_temp *= x[i];
      }
    }
  }
  return c;
}
int extraColumns(const mjModel *m) { return 6 + 2 * m->nu; }
void validatePowerSample(const Vec &row, const mjModel *m, const Power &c,
                         bool seed, const string &where) {
  auto x = row.data() + row.size() - extraColumns(m);
  auto physical = [](double t) { return isfinite(t) && t > -273.15; };
  if (!physical(x[0]))
    throw runtime_error(where + " missing or invalid ambient temperature");
  if ((isfinite(x[1]) && (x[1] < 0 || x[1] > 1)) ||
      (isfinite(x[2]) && !physical(x[2])) ||
      (isfinite(x[4 + 2 * m->nu]) && x[4 + 2 * m->nu] <= 0))
    throw runtime_error(where + " invalid SOC, temperature or bus voltage");
  for (int i = 0; i < 2 * m->nu; i++)
    if (isfinite(x[4 + i]) && !physical(x[4 + i]))
      throw runtime_error(where + " invalid temperature");
  if (seed) {
    if (!(x[1] >= 0 && x[1] <= 1) || !physical(x[2]) || !isfinite(x[3]) ||
        (c.pack.rp == 0 && x[3] != 0))
      throw runtime_error(
          where +
          " need SOC [0,1], battery temperature and RC voltage (0 without RC)");
    for (int i = 0; i < 2 * m->nu; i++)
      if (!physical(x[4 + i]))
        throw runtime_error(where + " missing initial motor temperatures");
  }
  for (int i = 0; i < m->nu; i++) {
    auto u = row[1 + m->nq + m->nv + i];
    if (c.drives[i].mode == "duty" && abs(u) > 1)
      throw runtime_error(where + " duty must be in [-1,1]");
    if (c.drives[i].mode != "servo" && m->actuator_ctrllimited[i] &&
        (u < m->actuator_ctrlrange[2 * i] ||
         u > m->actuator_ctrlrange[2 * i + 1]))
      throw runtime_error(where + " power command outside XML range");
  }
}
} // namespace sid
