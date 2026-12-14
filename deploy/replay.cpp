#include "../common/csv.hpp"
#include "runtime.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>

static std::string header(const std::vector<sysid::Port> &ports,
                          bool time = true) {
  std::string result = time ? "time" : "";
  for (const auto &p : ports)
    for (size_t k = 0; k < p.size; ++k) {
      if (!result.empty())
        result += ',';
      result += p.name + "[" + std::to_string(k) + "]";
    }
  return result;
}

struct Input {
  std::ifstream file;
  std::string line;
  std::vector<float> data;

  Input(const char *path, const std::vector<sysid::Port> &ports,
        bool time = true)
      : file(path) {
    if (!file || ports.empty())
      throw std::runtime_error(
          std::string("unreadable file or no matching ports: ") + path);
    const auto expected = header(ports, time);
    if (!next() || line != expected)
      throw std::runtime_error("expected CSV header: " + expected);
    size_t width = 0;
    for (const auto &p : ports)
      width += p.size;
    data.resize(width);
  }

  bool next() {
    if (!std::getline(file, line)) {
      if (file.bad())
        throw std::runtime_error("CSV read error");
      return false;
    }
    if (!line.empty() && line.back() == '\r')
      line.pop_back();
    return true;
  }

  const std::vector<float> &values(csv::Row row) {
    for (auto &v : data) {
      double value = row.number();
      if (std::abs(value) > std::numeric_limits<float>::max())
        throw std::runtime_error("float input overflow");
      v = static_cast<float>(value);
    }
    row.finish();
    return data;
  }
};

int main(int argc, char **argv) try {
  if (argc != 5 && argc != 6)
    throw std::runtime_error(
        "usage: sysid_replay MODEL ROBOT VERSION input.csv [initial.csv]");
  sysid::Runtime model(argv[1], argv[2], argv[3]);
  if (argc == 6) {
    Input seed(argv[5], model.memory_inputs(), false);
    if (!seed.next())
      throw std::runtime_error("missing initial state");
    model.reset(seed.values({seed.line}));
    if (seed.next())
      throw std::runtime_error("expected exactly one initial state");
  }
  Input file(argv[4], model.inputs());
  size_t rows = 0;
  while (file.next()) {
    try {
      csv::Row row{file.line};
      const double t = row.number();
      const auto &y = model.step(t, file.values(row));
      if (!rows)
        std::cout << std::setprecision(17) << header(model.outputs()) << '\n';
      std::cout << t;
      for (double value : y)
        std::cout << ',' << value;
      std::cout << '\n';
      ++rows;
    } catch (const std::exception &e) {
      throw std::runtime_error("row " + std::to_string(rows + 2) + ": " +
                               e.what());
    }
  }
  if (!rows || !std::cout.flush())
    throw std::runtime_error("no data or stream error");
  return 0;
} catch (const std::exception &e) {
  std::cerr << "sysid_replay: " << e.what() << '\n';
  return 1;
}
