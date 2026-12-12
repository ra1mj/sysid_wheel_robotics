#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <string>
#include <vector>
namespace imu {
using V = std::array<double, 3>;
using M = std::array<V, 3>;
struct Sample {
  double time = 0, temp = 0;
  V a{}, w{};
};
struct Log {
  std::deque<Sample> rows;
  bool temperature = false;
};
struct Rest {
  size_t first, end;
  Sample mean;
};
struct Segment {
  std::string kind;
  size_t first, end;
  V target;
  Sample mean;
};
struct Instrument {
  V bias{}, slope{};
  M scale{V{1, 0, 0}, V{0, 1, 0}, V{0, 0, 1}};
};
struct Profile {
  Instrument acc, gyro;
  M coupling{};
  double reference = 0, low = 0, high = 0;
  bool thermal = false;
};
inline double norm(const V &v) { return std::hypot(v[0], v[1], v[2]); }
inline double median(std::vector<double> &values) {
  auto mid = values.begin() + values.size() / 2;
  std::nth_element(values.begin(), mid, values.end());
  return *mid;
}
Sample average(const Log &, size_t first, size_t end);
bool stationary(const Log &, size_t first, size_t end, const Sample &);
std::vector<Segment> segments(const Log &, const std::string &,
                              bool checkMotion = true);
void save(const Profile &, const std::string &);
Profile loadProfile(const std::string &);
Profile fit(const std::vector<Segment> &, bool, bool, bool);
Profile biasOnly(const Log &);
void apply(const Profile &, Log &);
std::vector<Rest> rests(const Log &);
double advanceGravity(V &, const V &, double);
Profile selfCalibration(const Log &, const Log &);
void detect(const Log &, const std::string &);
void transitions(Log &, const Profile &, const std::vector<Segment> &);
void evaluate(const std::vector<Segment> &, const std::vector<Segment> &);
} // namespace imu
