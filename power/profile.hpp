#pragma once
#include "../common/csv.hpp"
#include <array>
#include <fstream>
#include <initializer_list>
#include <iomanip>

namespace power {
inline void readProfile(const std::string &path, const char *header,
                        std::initializer_list<double *> fields) {
  std::ifstream in(path);
  std::string line;
  if (!std::getline(in, line))
    throw std::runtime_error("cannot read " + path);
  if (!line.empty() && line.back() == '\r')
    line.pop_back();
  try {
    if (line != header || !std::getline(in, line))
      throw std::runtime_error("invalid profile header or missing row");
    csv::Row row{line};
    for (auto field : fields)
      *field = row.number();
    row.finish();
    char extra;
    if (in >> extra || in.bad())
      throw std::runtime_error("extra or unreadable profile data");
  } catch (const std::runtime_error &e) {
    throw std::runtime_error(path + ": " + e.what());
  }
}

template <class Model>
void writeProfile(const Model &m, const std::string &path, const char *header) {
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
} // namespace power
