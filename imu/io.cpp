#include "imu.hpp"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>
namespace imu {
using namespace std;
namespace {
const string raw = "time,ax,ay,az,gx,gy,gz";
const string fields = "axis,bias,slope,kx,ky,kz,gx,gy,gz";
const string metadata = "imu_v1,thermal,reference,low,high";
string line(istream &in) {
  string s;
  if (!getline(in, s))
    throw runtime_error("cannot read input or missing header");
  if (!s.empty() && s.back() == '\r')
    s.pop_back();
  return s;
}
struct Row {
  istringstream in;
  explicit Row(const string &s) : in(s) {}
  void comma() {
    char c;
    if (!(in >> c) || c != ',')
      throw runtime_error("expected CSV separator");
  }
  string name() {
    string s;
    getline(in, s, ',');
    return s;
  }
  double number(bool first = false) {
    if (!first)
      comma();
    double x;
    if (!(in >> x) || !isfinite(x))
      throw runtime_error("expected finite CSV number");
    return x;
  }
  V triple() { return {number(), number(), number()}; }
  void finish() {
    char c;
    if (in >> c)
      throw runtime_error("unexpected CSV columns");
  }
};
void write(ostream &out, const V &x) {
  for (double k : x)
    out << ',' << k;
}
ofstream output(const string &path) {
  ofstream out(path);
  out.exceptions(ios::badbit | ios::failbit);
  out << setprecision(17);
  return out;
}
} // namespace
Log load(const string &path) {
  ifstream in(path);
  auto head = line(in);
  Log log;
  log.temperature = head == raw + ",temperature";
  if (!log.temperature && head != raw)
    throw runtime_error("expected " + raw + "[,temperature]");
  for (string s; getline(in, s);) {
    Row r(s);
    Sample x;
    x.time = r.number(true);
    x.a = r.triple();
    x.w = r.triple();
    if (log.temperature)
      x.temp = r.number();
    r.finish();
    if (!log.rows.empty() && x.time <= log.rows.back().time)
      throw runtime_error("timestamps must increase");
    log.rows.push_back(x);
  }
  if (in.bad() || log.rows.empty())
    throw runtime_error("empty or unreadable log");
  return log;
}
void exportLog(const Log &log, const string &path) {
  auto out = output(path);
  out << raw << (log.temperature ? ",temperature" : "") << '\n';
  for (auto &x : log.rows) {
    out << x.time;
    write(out, x.a);
    write(out, x.w);
    if (log.temperature)
      out << ',' << x.temp;
    out << '\n';
  }
  out.close();
}
// A turn describes the integral around a single fixed sensor axis, not
// a general 3-D orientation change. Samples are held over [t[i], t[i+1]).
vector<Segment> segments(const Log &log, const string &path, bool checkMotion) {
  ifstream in(path);
  if (line(in) != "kind,first,end,x,y,z")
    throw runtime_error("expected kind,first,end,x,y,z");
  vector<Segment> result;
  auto &data = log.rows;
  for (string s; getline(in, s);) {
    Row r(s);
    Segment seg{};
    seg.kind = r.name();
    if (seg.kind != "pose" && seg.kind != "turn" && seg.kind != "rate")
      throw runtime_error("unknown reference " + s);
    auto idx = [&](bool first) {
      double n = r.number(first);
      if (n < 0 || n > data.size() || floor(n) != n)
        throw runtime_error("invalid row index: " + s);
      return size_t(n);
    };
    seg.first = idx(true);
    seg.end = idx(false);
    seg.target = r.triple();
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
      double sa = 0, sw = 0;
      for (size_t i = seg.first; i < seg.end; i++)
        for (int j = 0; j < 3; j++) {
          sa += pow(data[i].a[j] - avg.a[j], 2);
          sw += pow(data[i].w[j] - avg.w[j], 2);
        }
      if (checkMotion &&
          (sqrt(sa / (seg.end - seg.first)) > .5 ||
           sqrt(sw / (seg.end - seg.first)) > .05 || norm(avg.w) > .2))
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
  Row meta(line(in));
  if (meta.name() != "profile")
    throw runtime_error("invalid profile");
  double flag = meta.number(true);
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
    Row r(line(in));
    if (r.name() != string(i < 3 ? "a" : "g") + "xyz"[k])
      throw runtime_error("wrong profile axis order");
    s.bias[k] = r.number(true);
    s.slope[k] = r.number();
    s.scale[k] = r.triple();
    V c = r.triple();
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
