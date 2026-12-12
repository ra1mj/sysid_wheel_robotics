#pragma once
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace onboard {
// Numeric, unquoted, time-aligned CSV. A missed optional sample is '?'.
// Empty cells are rejected because they often indicate a column shift.
using Values = std::vector<double>;
inline double number(const std::string &value) {
  size_t n = 0;
  double x = std::stod(value, &n);
  if (n != value.size() || !std::isfinite(x))
    throw std::runtime_error("expected a finite number");
  return x;
}
struct Log {
  std::string path;
  std::map<std::string, size_t> columns;
  std::vector<Values> rows;
  explicit Log(const std::string &file) : path(file) {
    std::ifstream in(path);
    size_t line = 0;
    for (std::string text; std::getline(in, text);) {
      ++line;
      if (!text.empty() && text.back() == '\r')
        text.pop_back();
      try {
        if (text.empty() || text.back() == ',')
          throw std::runtime_error("empty field");
        Values row;
        std::istringstream stream(text);
        for (std::string field; std::getline(stream, field, ',');) {
          if (field.empty())
            throw std::runtime_error("empty field");
          if (line == 1) {
            if (field.find_first_of(" \t\"") != std::string::npos ||
                !columns.emplace(field, columns.size()).second)
              throw std::runtime_error("invalid or duplicate header " + field);
          } else
            row.push_back(field == "?"
                              ? std::numeric_limits<double>::quiet_NaN()
                              : number(field));
        }
        if (line == 1) {
          if (!has("time"))
            throw std::runtime_error("missing time column");
        } else {
          if (row.size() != columns.size())
            throw std::runtime_error("wrong column count");
          double t = row.at(columns.at("time"));
          if (!std::isfinite(t) ||
              (!rows.empty() && t <= at(rows.size() - 1, "time")))
            throw std::runtime_error("time must increase");
          rows.push_back(std::move(row));
        }
      } catch (const std::exception &e) {
        throw std::runtime_error(path + ":" + std::to_string(line) + ": " +
                                 e.what());
      }
    }
    if (rows.size() < 3 || in.bad())
      throw std::runtime_error("need at least 3 samples in " + path);
  }
  bool has(const std::string &key) const { return columns.count(key); }
  double get(size_t i, const std::string &key) const {
    auto c = columns.find(key);
    return c == columns.end() ? std::numeric_limits<double>::quiet_NaN()
                              : rows.at(i)[c->second];
  }
  double at(size_t i, const std::string &key) const {
    auto v = get(i, key);
    if (!std::isfinite(v))
      throw std::runtime_error(path + ":" + std::to_string(i + 2) +
                               ": missing " + key);
    return v;
  }
  std::vector<std::string> axes(const std::string &prefix) const {
    std::vector<std::string> names;
    for (auto &[key, index] : columns)
      if (key.rfind(prefix, 0) == 0 && key.size() > prefix.size())
        names.push_back(key.substr(prefix.size()));
    return names;
  }
};
} // namespace onboard
