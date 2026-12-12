#include "power.hpp"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <set>
#include <sstream>
#include <stdexcept>

namespace sid {
using namespace std;
namespace {
bool scalar(const mjModel *m, int j) {
  return m->jnt_type[j] == mjJNT_HINGE || m->jnt_type[j] == mjJNT_SLIDE;
}
double *attribute(const mjModel *m, const string &type) {
  if (type == "damping")
    return m->dof_damping;
  if (type == "armature")
    return m->dof_armature;
  if (type == "frictionloss")
    return m->dof_frictionloss;
  throw runtime_error("unknown parameter " + type);
}
bool electrical(const string &type) {
  return type == "case_lag" || type == "damping_temp" ||
         type == "friction_temp" || type == "pack_r_scale" ||
         type == "r_scale" || type == "k_scale";
}
double delta(const string &type) { return type == "armature" ? 1e-5 : 1e-4; }
} // namespace

Spec parameters(const mjModel *m, const string &file, const Power *power) {
  Spec spec;
  if (file.empty()) {
    for (int j = 0; j < m->njnt; j++)
      if (scalar(m, j)) {
        auto name = mj_id2name(m, mjOBJ_JOINT, j);
        if (!name)
          throw runtime_error(
              "name hinge/slide joints or select parameters with --params");
        int d = m->jnt_dofadr[j];
        for (string type : {"damping", "armature", "frictionloss"}) {
          double p = attribute(m, type)[d], high = type == "armature" ? 1 : 7;
          spec.push_back(
              {type, name, {d}, p, {0, max(high, 2 * p), delta(type)}});
        }
      }
  } else {
    ifstream in(file);
    if (!in)
      throw runtime_error("cannot open " + file);
    set<pair<string, int>> used;
    for (string line; getline(in, line);) {
      istringstream words(line.substr(0, line.find('#')));
      string type, names, extra;
      if (!(words >> type))
        continue;
      double lo, hi;
      if (!(words >> names >> lo >> hi) || words >> extra || !isfinite(hi) ||
          !(lo < hi) || names.back() == ',')
        throw runtime_error("expected: type target[,target] lower upper: " +
                            line);
      bool temperature = type == "damping_temp" || type == "friction_temp";
      if (!temperature && lo < 0)
        throw runtime_error("negative bounds require temperature slopes");
      bool body = type == "mass_scale", gain = type == "gain_scale";
      if ((body || gain || (electrical(type) && !temperature)) && lo <= 0)
        throw runtime_error("scale must stay positive");
      Parameter param{type, names, {}, 0, {lo, hi, delta(type)}};
      istringstream items(names);
      for (string name; getline(items, name, ',');) {
        if (electrical(type)) {
          if (!power)
            throw runtime_error(type + " requires --power");
          int id = type == "pack_r_scale"
                       ? (name == "pack" ? 0 : -1)
                       : mj_name2id(m, mjOBJ_ACTUATOR, name.c_str());
          if (id < 0 || !used.emplace(type, id).second)
            throw runtime_error("unknown or repeated power target " + name);
          param.initial += power->initial(type, id);
          param.ids.push_back(id);
          continue;
        }
        int id = mj_name2id(m,
                            body   ? mjOBJ_BODY
                            : gain ? mjOBJ_ACTUATOR
                                   : mjOBJ_JOINT,
                            name.c_str());
        if (id < 0 || !used.emplace(type, id).second)
          throw runtime_error("unknown or repeated target: " + name);
        if (body) {
          if (!id || m->body_mass[id] <= 0)
            throw runtime_error("need massive body: " + name);
          param.initial = 1;
        } else if (gain) {
          if (power && power->drives.at(id).mode != "servo")
            throw runtime_error(
                "gain_scale requires servo mode when using --power");
          if (m->actuator_gaintype[id] != mjGAIN_FIXED ||
              (m->actuator_biastype[id] != mjBIAS_NONE &&
               m->actuator_biastype[id] != mjBIAS_AFFINE))
            throw runtime_error(
                "gain_scale requires fixed gain with none/affine bias");
          param.initial = 1;
        } else {
          if (!scalar(m, id))
            throw runtime_error("select hinge/slide joints: " + name);
          id = m->jnt_dofadr[id];
          param.initial += attribute(m, type)[id];
        }
        param.ids.push_back(id);
      }
      if (!body && !gain)
        param.initial /= param.ids.size();
      param.initial = clamp(param.initial, lo, hi);
      spec.push_back(param);
    }
  }
  if (spec.empty())
    throw runtime_error("no parameters to fit");
  return spec;
}

// Applied once per fresh model. Positive mass scaling preserves geometry and
// the central inertia's physical consistency, including triangle inequalities.
void applyParams(mjModel *m, const Spec &spec, const Vec &x) {
  for (size_t i = 0; i < x.size(); i++) {
    auto &p = spec[i];
    if (electrical(p.type))
      continue;
    for (int id : p.ids) {
      if (p.type == "mass_scale") {
        m->body_mass[id] *= x[i];
        for (int k = 0; k < 3; k++)
          m->body_inertia[3 * id + k] *= x[i];
      } else if (p.type == "gain_scale") {
        m->actuator_gainprm[mjNGAIN * id] *= x[i];
        for (int k = 0; k < 3; k++)
          m->actuator_biasprm[mjNBIAS * id + k] *= x[i];
      } else
        attribute(m, p.type)[id] = x[i];
    }
  }
}
string quotedCSV(const string &s) {
  if (s.find_first_of(",\"\r\n") == string::npos)
    return s;
  string out = "\"";
  for (char c : s) {
    if (c == '"')
      out += '"';
    out += c;
  }
  return out + '"';
}
void save(mjModel *m, const Spec &spec, const Vec &x) {
  applyParams(m, spec, x);
  Data d(mj_makeData(m), mj_deleteData);
  mj_setConst(m, d.get());
  ofstream out("parameters.csv"), report("fit.csv");
  out.exceptions(ios::badbit | ios::failbit);
  report.exceptions(ios::badbit | ios::failbit);
  out << setprecision(16) << "joint,damping,armature,frictionloss\n";
  for (int j = 0; j < m->njnt; j++)
    if (scalar(m, j)) {
      auto name = mj_id2name(m, mjOBJ_JOINT, j);
      int a = m->jnt_dofadr[j];
      out << quotedCSV(name ? name : "joint#" + to_string(j)) << ','
          << m->dof_damping[a] << ',' << m->dof_armature[a] << ','
          << m->dof_frictionloss[a] << '\n';
    }
  report << setprecision(16)
         << "parameter,targets,start,fitted,lower,upper,at_bound\n";
  for (size_t i = 0; i < x.size(); i++) {
    const auto &p = spec[i];
    report << p.type << ',' << quotedCSV(p.targets) << ',' << p.initial << ','
           << x[i] << ',' << p.bound.low << ',' << p.bound.high << ','
           << (x[i] == p.bound.low || x[i] == p.bound.high) << '\n';
  }
  out.close();
  report.close();
  vector<char> buffer(mj_sizeModel(m));
  mj_saveModel(m, nullptr, buffer.data(), buffer.size());
  ofstream binary("fitted.mjb", ios::binary);
  binary.exceptions(ios::badbit | ios::failbit);
  binary.write(buffer.data(), buffer.size());
  binary.close();
}
} // namespace sid
