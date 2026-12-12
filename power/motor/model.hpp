#pragma once

#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>

namespace motor {

inline constexpr char header[] = "r25,alpha,k25,beta,capacity,cooling";

// Equivalent motor-side SI variables; Kt = Ke only with consistent voltage,
// current, angle and torque conventions. Temperature differences are in K.
struct Model {
  double r25, alpha, k25, beta, capacity, cooling;

  double resistance(double temp) const {
    return r25 * (1 + alpha * (temp - 25));
  }
  double constant(double temp) const { return k25 * (1 + beta * (temp - 25)); }

  void validate() const {
    for (double x : {r25, alpha, k25, beta, capacity, cooling})
      if (!std::isfinite(x))
        throw std::runtime_error("nonfinite motor parameter");
    if (r25 <= 0 || k25 <= 0 || capacity <= 0 || cooling <= 0)
      throw std::runtime_error(
          "motor R25, K25, capacity and cooling must be positive");
  }

  // Exact solution of C*dT/dt = I^2*R(T) - h*(T - ambient), holding I
  // and ambient constant on this interval. Return NaN on invalid trials.
  double advance(double temp, double ambient, double current, double dt) const {
    const double invalid = std::numeric_limits<double>::quiet_NaN();
    if (!(dt >= 0) || !(resistance(temp) > 0) || !(constant(temp) > 0))
      return invalid;
    const double amp2 = current * current;
    const double z = (amp2 * r25 * alpha - cooling) * dt / capacity;
    const double heat = amp2 * resistance(temp) - cooling * (temp - ambient);
    const double next =
        temp + (heat * dt / capacity) * (z == 0 ? 1 : std::expm1(z) / z);
    if (!std::isfinite(next) || !(resistance(next) > 0) ||
        !(constant(next) > 0))
      return invalid;
    return next;
  }
};

inline void save(const Model &m, const std::string &path) {
  m.validate();
  std::ofstream f(path);
  f.exceptions(std::ios::failbit | std::ios::badbit);
  f << header << '\n'
    << std::setprecision(17) << m.r25 << ',' << m.alpha << ',' << m.k25 << ','
    << m.beta << ',' << m.capacity << ',' << m.cooling << '\n';
  f.close();
}

inline Model load(const std::string &path) {
  std::ifstream file(path);
  std::string line;
  auto fail = std::runtime_error("invalid motor profile: " + path);
  if (!std::getline(file, line))
    throw fail;
  if (!line.empty() && line.back() == '\r')
    line.pop_back();
  if (line != header || !std::getline(file, line))
    throw fail;
  std::istringstream row(line);
  Model m{};
  for (double *field :
       {&m.r25, &m.alpha, &m.k25, &m.beta, &m.capacity, &m.cooling}) {
    char sep;
    if ((field != &m.r25 && (!(row >> sep) || sep != ',')) || !(row >> *field))
      throw fail;
  }
  char extra;
  if ((row >> extra) || (file >> extra) || file.bad())
    throw fail;
  m.validate();
  return m;
}
} // namespace motor
