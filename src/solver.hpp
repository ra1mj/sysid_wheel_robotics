#pragma once
#include <string>
#include <vector>

namespace sid {
using Vec = std::vector<double>;
using Matrix = std::vector<Vec>;
struct Bound {
  double low, high, difference;
};
struct Options {
  std::string solver = "lm";
  int iterations = 20, generations = 30, population = 24, threads = 8;
  unsigned seed = 42;
  bool dense = false;
  double huber = 0;
};
} // namespace sid
