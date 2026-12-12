#pragma once
#include "../common/csv.hpp"
#include "imu.hpp"
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <stdexcept>
#include <string_view>

namespace imu {
inline const std::string raw = "time,ax,ay,az,gx,gy,gz";

inline std::string line(std::istream &in) {
  std::string s;
  if (!std::getline(in, s))
    throw std::runtime_error("cannot read input or missing header");
  if (!s.empty() && s.back() == '\r')
    s.pop_back();
  return s;
}

using csv::Row;
inline V triple(Row &r) { return {r.number(), r.number(), r.number()}; }
template <class Consume>
bool readSamples(const std::string &path, Consume consume) {
  std::ifstream in(path);
  auto header = line(in);
  bool temp = header == raw + ",temperature";
  if (header != raw && !temp)
    throw std::runtime_error("expected " + raw + "[,temperature]");
  std::size_t n = 0;
  double previous = -std::numeric_limits<double>::infinity();
  try {
    for (std::string s; std::getline(in, s); ++n) {
      Row r{s};
      Sample x;
      x.time = r.number();
      x.a = triple(r);
      x.w = triple(r);
      if (temp)
        x.temp = r.number();
      r.finish();
      if (x.time <= previous)
        throw std::runtime_error("timestamps must increase");
      consume(x);
      previous = x.time;
    }
  } catch (const std::runtime_error &e) {
    throw std::runtime_error(path + ":" + std::to_string(n + 2) + ": " +
                             e.what());
  }
  if (in.bad() || !n)
    throw std::runtime_error("empty or unreadable log: " + path);
  return temp;
}

inline Log load(const std::string &path) {
  Log log;
  log.temperature =
      readSamples(path, [&](const Sample &x) { log.rows.push_back(x); });
  return log;
}
inline std::ofstream output(const std::string &path) {
  std::ofstream out(path);
  out.exceptions(std::ios::badbit | std::ios::failbit);
  out << std::setprecision(17);
  return out;
}
inline void exportLog(const Log &log, const std::string &path) {
  auto out = output(path);
  out << raw << (log.temperature ? ",temperature" : "") << '\n';
  for (auto &x : log.rows) {
    csv::write(out, log.temperature ? ',' : '\n', x.time, x.a[0], x.a[1],
               x.a[2], x.w[0], x.w[1], x.w[2]);
    if (log.temperature)
      csv::write(out, '\n', x.temp);
  }
  out.close();
}
} // namespace imu
