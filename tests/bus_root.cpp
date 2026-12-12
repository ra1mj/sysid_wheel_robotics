#include "../src/bus_root.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>

int main() try {
  using sid::highRoot;
  auto check = [](double got, double expected, double tolerance = 1e-11) {
    if (!std::isfinite(got) || std::abs(got - expected) > tolerance)
      throw std::runtime_error("expected " + std::to_string(expected) +
                               ", got " + std::to_string(got));
  };
  auto reject = [](double got) {
    if (!std::isnan(got))
      throw std::runtime_error(
          "invalid input or infeasible load must give NaN");
  };
  // e=24 V, r_pack=0.4 ohm, emf=30 V, R_motor=0.2 ohm, duty=1,
  // 1450 W auxiliary load, regenerative drive. Both endpoints are negative.
  auto regen = [](double v) {
    return v * (24 - v) - .4 * (1450 + v * (v - 30) / .2);
  };
  check(highRoot(12, 24, {30, 10}, regen), 14 + std::sqrt(8. / 3));

  // Disconnected feasible regions. A single global sign bracket can pick
  // the low root at 1 and miss the two higher roots at 4 and 6.
  auto multi = [](double x) {
    return x < 3 ? 1.5 * (1 - x) : (x - 4) * (6 - x);
  };
  check(highRoot(0, 10, {11, 3, 3, 0, -1, 2, 10}, multi), 6);
  check(highRoot(0, 9, {}, [](double v) { return 4.5 - v; }), 4.5);
  check(highRoot(0, 8, {}, [](double v) { return -(v - 3) * (v - 3); }), 3);
  check(highRoot(1, 6, {3}, [](double v) { return -std::abs(v - 3); }), 3);
  check(highRoot(2, 8, {}, [](double v) { return (v - 2) * (7 - v); }), 7);
  check(highRoot(2, 8, {}, [](double v) { return 2 - v; }), 2);
  check(highRoot(0, 0, {}, [](double v) { return v; }), 0);
  check(highRoot(1, 9, {}, [](double) { return 0.; }), 9);
  for (double scale : {1e-250, 1e250})
    check(highRoot(0, 15, {6, 7.25},
                   [=](double v) { return scale * (v - 2.25) * (10.75 - v); }),
          10.75);

  reject(highRoot(12, 24, {}, [&](double v) { return regen(v) - 9; }));
  reject(highRoot(3, 4, {}, [](double v) { return v; }));
  reject(highRoot(4, 3, {}, [](double v) { return v - 5; }));
  reject(highRoot(0, 1, {}, [](double) { return -3.; }));
  reject(highRoot(1, 1, {}, [](double) { return -1.; }));
  reject(highRoot(0, 1, {},
                  [](double v) { return -1. - 1e-15 * (v - .5) * (v - .5); }));
  // Full-drive startup, zero back EMF, e=24 V, r_pack=.2, R_motor=.1.
  // A resistive load can have its stable operating point below e/2.
  check(highRoot(0, 24, {},
                 [](double v) { return v * (24 - v) - .2 * v * v / .1; }),
        8);
  reject(highRoot(0, 2, {}, [](double v) { return v == 1 ? NAN : 1 - v; }));
  std::cout << "Piecewise battery equilibrium tests passed\n";
  return 0;
} catch (const std::exception &e) {
  std::cerr << e.what() << '\n';
  return 1;
}
