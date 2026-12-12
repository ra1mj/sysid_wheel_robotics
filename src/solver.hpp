#pragma once
#include <functional>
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
  double huber = 0;
};
// An empty residual indicates a physically invalid trial (e.g. unstable
// simulation).
using Evaluate = std::function<Vec(const Vec &)>;
Vec optimize(const Evaluate &, Vec, const std::vector<Bound> &,
             const Options &);
} // namespace sid
