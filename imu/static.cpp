#include "csv.hpp"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace imu {
// Non-overlapping short blocks avoid classifying a long rest with a brief
// rotation as stationary. Merge only blocks with a consistent gravity vector.
namespace {
double distance(V x, const V &y) {
  for (int j = 0; j < 3; j++)
    x[j] -= y[j];
  return norm(x);
}
} // namespace
Sample average(const Log &data, size_t first, size_t end) {
  Sample mean;
  for (size_t i = first; i < end; i++) {
    auto &x = data.rows[i];
    mean.temp += x.temp / (end - first);
    for (int k = 0; k < 3; k++) {
      mean.a[k] += x.a[k] / (end - first);
      mean.w[k] += x.w[k] / (end - first);
    }
  }
  mean.time = data.rows[first].time;
  return mean;
}
bool stationary(const Log &data, size_t first, size_t end, const Sample &mean) {
  double sa = 0, sw = 0;
  for (size_t i = first; i < end; i++)
    for (int j = 0; j < 3; j++) {
      sa += std::pow(data.rows[i].a[j] - mean.a[j], 2);
      sw += std::pow(data.rows[i].w[j] - mean.w[j], 2);
    }
  return norm(mean.w) <= .2 && std::sqrt(sa / (end - first)) <= .5 &&
         std::sqrt(sw / (end - first)) <= .05;
}
std::vector<Rest> rests(const Log &data) {
  auto &d = data.rows;
  std::vector<Rest> result;
  size_t begin = 0;
  double lastTime = d.front().time;
  auto flush = [&](size_t end) {
    if (end < begin + 5 || d[end - 1].time - d[begin].time < 1)
      return;
    auto mean = average(data, begin, end);
    result.push_back({begin, end, mean});
  };
  V initial{};
  for (size_t first = 0; first < d.size();) {
    size_t end = first + 1;
    while (end < d.size() && d[end].time - d[first].time < .25 &&
           d[end].time - d[end - 1].time < .1)
      ++end;
    auto mean = average(data, first, end);
    bool stable = end - first >= 5 && norm(mean.w) < .05 &&
                  std::abs(norm(mean.a) - 9.80665) < 2;
    for (size_t i = first; i < end && stable; i++)
      stable = distance(d[i].a, mean.a) < .35 && distance(d[i].w, mean.w) < .03;
    if (!stable || d[first].time - lastTime >= .1 ||
        distance(initial, mean.a) > .2) {
      flush(first);
      begin = stable ? first : end;
    }
    if (begin == first)
      initial = mean.a;
    lastTime = d[end - 1].time;
    first = end;
  }
  flush(d.size());
  return result;
}
void detect(const Log &data, const std::string &path) {
  Log output;
  output.temperature = data.temperature;
  std::cout << "kind,first,end,x,y,z\n";
  for (auto &interval : rests(data)) {
    auto &mean = interval.mean;
    auto begin = interval.first, end = interval.end;
    output.rows.push_back(mean);
    auto largest =
        std::max_element(mean.a.begin(), mean.a.end(), [](double a, double b) {
          return std::abs(a) < std::abs(b);
        });
    if (std::abs(*largest) < .98 * norm(mean.a))
      continue;
    V direction{};
    direction[largest - mean.a.begin()] = std::copysign(1., *largest);
    std::cout << "pose," << begin << ',' << end;
    for (double v : direction)
      std::cout << ',' << v;
    std::cout << '\n';
  }
  if (output.rows.empty())
    throw std::runtime_error("no static windows of at least one second");
  exportLog(output, path);
  std::cerr << output.rows.size()
            << " static means saved. Check tentative axis labels against your "
               "fixture before use.\n";
}
} // namespace imu
