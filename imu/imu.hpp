#pragma once
#include <array>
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
  std::vector<Sample> rows;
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
double norm(const V &);
Log load(const std::string &);
std::vector<Segment> segments(const Log &, const std::string &,
                              bool checkMotion = true);
void save(const Profile &, const std::string &);
Profile loadProfile(const std::string &);
void exportLog(const Log &, const std::string &);
Profile fit(const std::vector<Segment> &, bool, bool, bool);
Profile biasOnly(const Log &);
void apply(const Profile &, Log &);
std::vector<Rest> rests(const Log &);
void advanceGravity(V &, const V &, double);
Profile selfCalibration(const Log &, const Log &);
void detect(const Log &, const std::string &);
void transitions(const Log &, const Log &, const std::vector<Segment> &);
void evaluate(const std::vector<Segment> &, const std::vector<Segment> &);
} // namespace imu
