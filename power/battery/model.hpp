#pragma once
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <string>

// SI units except SOC (fraction of full charge) and temperature (degrees C).
// Cell and pack quantities must not be mixed. Positive current is discharge.
namespace battery {
inline constexpr char header[] = "ocv,ocv_soc,ocv_temp,r0,r0_soc,r0_temp,rp,"
                                 "tau,soc_min,soc_max,temp_min,temp_max";

struct Model {
  double ocv = 0, ocv_soc = 0, ocv_temp = 0;
  double r0 = 0, r0_soc = 0, r0_temp = 0;
  double rp = 0, tau = 1;
  double soc_min = 0, soc_max = 1, temp_min = 25, temp_max = 25;

  double openCircuit(double soc, double temp) const {
    return ocv + ocv_soc * (soc - .5) + ocv_temp * (temp - 25.);
  }
  double resistance(double soc, double temp) const {
    return r0 + r0_soc * (soc - .5) + r0_temp * (temp - 25.);
  }
  double polarize(double vp, double discharge_A, double dt_s) const {
    if (!(dt_s >= 0 && std::isfinite(dt_s)))
      throw std::invalid_argument("battery: invalid timestep");
    if (rp == 0)
      return 0;
    return vp - std::expm1(-dt_s / tau) * (rp * discharge_A - vp);
  }
  bool covers(double soc, double temp) const {
    return soc >= soc_min && soc <= soc_max && temp >= temp_min &&
           temp <= temp_max;
  }
  std::array<double, 12> fields() const {
    return {ocv, ocv_soc, ocv_temp, r0,      r0_soc,   r0_temp,
            rp,  tau,     soc_min,  soc_max, temp_min, temp_max};
  }
  void validate() const {
    for (double x : fields())
      if (!std::isfinite(x))
        throw std::runtime_error("battery: nonfinite parameter");
    if (soc_min < 0 || soc_min > soc_max || soc_max > 1 ||
        temp_min > temp_max || ocv_soc < 0 || rp < 0 || tau <= 0)
      throw std::runtime_error(
          "battery: invalid range, OCV slope or RC parameters");
    // Both functions are affine. Their extrema on the calibration rectangle
    // occur at its corners, not necessarily in the observed data.
    for (double s : {soc_min, soc_max})
      for (double t : {temp_min, temp_max}) {
        double e = openCircuit(s, t), r = resistance(s, t);
        if (!std::isfinite(e) || !std::isfinite(r) || e <= 0 || r <= 0)
          throw std::runtime_error(
              "battery: nonpositive or invalid OCV/R0 in fitted range");
      }
  }
};

inline Model load(const std::string &path) {
  std::ifstream in(path);
  std::string s;
  if (!std::getline(in, s))
    throw std::runtime_error("battery: cannot read " + path);
  if (!s.empty() && s.back() == '\r')
    s.pop_back();
  if (s != header || !std::getline(in, s))
    throw std::runtime_error("battery: expected header and profile row in " +
                             path);
  std::istringstream row(s);
  Model m;
  char sep;
  bool first = true;
  for (double *value :
       {&m.ocv, &m.ocv_soc, &m.ocv_temp, &m.r0, &m.r0_soc, &m.r0_temp, &m.rp,
        &m.tau, &m.soc_min, &m.soc_max, &m.temp_min, &m.temp_max}) {
    if ((!first && (!(row >> sep) || sep != ',')) || !(row >> *value))
      throw std::runtime_error("battery: malformed profile row in " + path);
    first = false;
  }
  if ((row >> sep) || (in >> sep) || in.bad())
    throw std::runtime_error("battery: extra or unreadable profile data in " +
                             path);
  m.validate();
  return m;
}

inline void save(const Model &m, const std::string &path) {
  m.validate();
  std::ofstream out(path);
  out.exceptions(std::ios::badbit | std::ios::failbit);
  out << header << '\n' << std::setprecision(17);
  const char *sep = "";
  for (double x : m.fields()) {
    out << sep << x;
    sep = ",";
  }
  out << '\n';
  out.close();
}
} // namespace battery
