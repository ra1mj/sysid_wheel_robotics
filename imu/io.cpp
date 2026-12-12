#include "csv.hpp"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <stdexcept>
namespace imu {
using namespace std;
namespace {
const string fields = "axis,bias,slope,kx,ky,kz,gx,gy,gz";
const string metadata = "imu_v1,thermal,reference,low,high";
void write(ostream &out, const V &x) {
  for (double k : x)
    out << ',' << k;
}
} // namespace
// A turn describes the integral around a single fixed sensor axis, not
// a general 3-D orientation change. Samples are held over [t[i], t[i+1]).
vector<Segment> segments(const Log &log, const string &path, bool checkMotion) {
  ifstream in(path);
  if (line(in) != "kind,first,end,x,y,z")
    throw runtime_error("expected kind,first,end,x,y,z");
  vector<Segment> result;
  auto &data = log.rows;
  for (string s; getline(in, s);) {
    Row r{s};
    Segment seg{};
    seg.kind = r.name();
    if (seg.kind != "pose" && seg.kind != "turn" && seg.kind != "rate")
      throw runtime_error("unknown reference " + s);
    auto idx = [&]() {
      double n = r.number();
      if (n < 0 || n > data.size() || floor(n) != n)
        throw runtime_error("invalid row index: " + s);
      return size_t(n);
    };
    seg.first = idx();
    seg.end = idx();
    seg.target = triple(r);
    r.finish();
    if (seg.end < seg.first + 5 ||
        (!result.empty() && result.back().end > seg.first))
      throw runtime_error(
          "segments must be sorted, nonoverlapping and >=5 samples");
    double dt = (data[seg.end - 1].time - data[seg.first].time) /
                (seg.end - seg.first - 1);
    auto &avg = seg.mean;
    for (size_t i = seg.first; i < seg.end; i++) {
      auto &x = data[i];
      double w = seg.kind == "turn" && i + 1 < seg.end
                     ? data[i + 1].time - x.time
                     : dt;
      if (seg.kind == "turn" && (w < .5 * dt || w > 1.5 * dt))
        throw runtime_error("irregular timing in turn");
      avg.time += w;
      for (int j = 0; j < 3; j++) {
        avg.a[j] += w * x.a[j];
        avg.w[j] += w * x.w[j];
      }
      avg.temp += w * x.temp;
    }
    for (int j = 0; j < 3; j++) {
      avg.a[j] /= avg.time;
      avg.w[j] /= avg.time;
    }
    avg.temp /= avg.time;
    if (seg.kind == "pose") {
      if (abs(norm(seg.target) - 1) > 1e-5)
        throw runtime_error("pose requires unit direction");
      if (checkMotion && !stationary(log, seg.first, seg.end, avg))
        throw runtime_error("motion detected in pose " + s);
    }
    result.push_back(seg);
  }
  if (result.empty() || in.bad())
    throw runtime_error("no valid segments");
  return result;
}
void save(const Profile &p, const string &path) {
  auto out = output(path);
  out << metadata << "\nprofile," << p.thermal << ',' << p.reference << ','
      << p.low << ',' << p.high << '\n'
      << fields << '\n';
  for (int i = 0; i < 6; i++) {
    const auto &s = i < 3 ? p.acc : p.gyro;
    int k = i % 3;
    out << (i < 3 ? 'a' : 'g') << "xyz"[k] << ',' << s.bias[k] << ','
        << s.slope[k];
    write(out, s.scale[k]);
    write(out, i < 3 ? V{} : p.coupling[k]);
    out << '\n';
  }
  out.close();
}
Profile loadProfile(const string &path) {
  ifstream in(path);
  if (line(in) != metadata)
    throw runtime_error("unsupported IMU profile");
  Profile p;
  auto header = line(in);
  Row meta{header};
  if (meta.name() != "profile")
    throw runtime_error("invalid profile");
  double flag = meta.number();
  if (flag != 0 && flag != 1)
    throw runtime_error("invalid thermal flag");
  p.thermal = flag == 1;
  p.reference = meta.number();
  p.low = meta.number();
  p.high = meta.number();
  meta.finish();
  if (p.reference < p.low || p.reference > p.high || line(in) != fields)
    throw runtime_error("invalid profile fields");
  for (int i = 0; i < 6; i++) {
    auto &s = i < 3 ? p.acc : p.gyro;
    int k = i % 3;
    auto text = line(in);
    Row r{text};
    if (r.name() != string(i < 3 ? "a" : "g") + "xyz"[k])
      throw runtime_error("wrong profile axis order");
    s.bias[k] = r.number();
    s.slope[k] = r.number();
    s.scale[k] = triple(r);
    V c = triple(r);
    r.finish();
    if (i >= 3)
      p.coupling[k] = c;
    else if (norm(c) > 0)
      throw runtime_error("unexpected accelerometer coupling");
  }
  string extra;
  if (in >> extra)
    throw runtime_error("extra profile data");
  return p;
}
} // namespace imu
