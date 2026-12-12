// Differential-drive yaw calibration with only onboard encoder and gyro data.
#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
using std::abs;
using std::runtime_error;
using Vec = std::vector<double>;
struct Encoder {
  double t, left, right;
};
struct Interval {
  double start, end, rate;
};
struct Data {
  std::vector<Encoder> wheels;
  std::vector<Interval> intervals;
};
struct Options {
  double track = 0, window = .12, maxLag = .15, lag = 0;
  double distance = 0, leftTurn = 0, rightTurn = 0;
  bool fixed = false;
};
constexpr const char *usage =
    R"(gyro_drive_id train.csv test.csv [--track METERS | --straight METERS LEFT_RAD RIGHT_RAD]
    [--max-lag SECONDS | --lag SECONDS] [--window SECONDS]
Header: time,left,right,gz. Seconds, cumulative radians (forward positive),
gyro rad/s (CCW positive). Use ? for missing wheel pair or missing gyro.
Positive lag means the gyro reports a motion later than the encoders.
Without --track or --straight, only dimensionless geometry is observable.)";

double number(const std::string &word) {
  std::istringstream s(word);
  double x;
  char extra;
  if (!(s >> x) || s >> extra || !std::isfinite(x))
    throw runtime_error("expected finite number");
  return x;
}
Options options(int argc, char **argv) {
  Options o;
  bool anchor = false, timing = false;
  for (int i = 3; i < argc;) {
    std::string flag = argv[i++];
    auto value = [&]() {
      if (i >= argc)
        throw runtime_error(usage);
      return number(argv[i++]);
    };
    if (flag == "--window")
      o.window = value();
    else if (flag == "--lag" && !timing) {
      o.fixed = timing = true;
      o.lag = value();
      o.maxLag = abs(o.lag);
    } else if (flag == "--max-lag" && !timing) {
      timing = true;
      o.maxLag = value();
    } else if (flag == "--track" && !anchor) {
      anchor = true;
      o.track = value();
      if (o.track <= 0)
        throw runtime_error("--track must be positive");
    } else if (flag == "--straight" && !anchor) {
      anchor = true;
      o.distance = value();
      o.leftTurn = value();
      o.rightTurn = value();
      if (o.distance == 0 || o.leftTurn * o.distance <= 0 ||
          o.rightTurn * o.distance <= 0)
        throw runtime_error("distance and both wheel angle increments must "
                            "have the same nonzero sign");
    } else
      throw runtime_error(usage);
  }
  if (o.window <= 0 || (!o.fixed && o.maxLag <= 0))
    throw runtime_error(usage);
  return o;
}

double quantile(Vec v, double q) {
  auto it = v.begin() + static_cast<size_t>(q * (v.size() - 1));
  std::nth_element(v.begin(), it, v.end());
  return *it;
}
void checkClock(const Vec &spacings, double window) {
  if (spacings.size() < 5)
    throw runtime_error("not enough samples");
  double dt = quantile(spacings, .5);
  if (!(dt > 0 && dt <= window * .501))
    throw runtime_error(
        "increase --window to cover at least two sample intervals");
  for (double t : spacings)
    if (!(t > 0 && t <= std::max(4 * dt, window * .6)))
      throw runtime_error("timestamp gap or duplicate sensor sample; use a "
                          "continuous recording");
}
Data read(const char *path, const Options &o, bool train) {
  std::ifstream f(path);
  std::string line;
  if (!std::getline(f, line))
    throw runtime_error(std::string("cannot read ") + path);
  if (!line.empty() && line.back() == '\r')
    line.pop_back();
  if (line != "time,left,right,gz")
    throw runtime_error("expected header time,left,right,gz");
  Data data;
  Vec gyroTime, gyro, ed, gd;
  double last = -std::numeric_limits<double>::infinity(), t0 = 0;
  int n = 1;
  while (std::getline(f, line)) {
    ++n;
    try {
      if (!line.empty() && line.back() == '\r')
        line.pop_back();
      std::istringstream row(line);
      std::array<std::string, 4> fields;
      for (auto &word : fields)
        if (!std::getline(row, word, ','))
          throw runtime_error("short row");
      bool wheel = fields[1] != "?", imu = fields[3] != "?";
      if (!row.eof() || wheel != (fields[2] != "?") || (!wheel && !imu))
        throw runtime_error("need wheel pair and/or gyro");
      if (n == 2)
        t0 = number(fields[0]);
      double time = number(fields[0]) - t0;
      if (!std::isfinite(time) || time < last)
        throw runtime_error("timestamps must be sorted");
      last = time;
      if (wheel) {
        if (!data.wheels.empty())
          ed.push_back(time - data.wheels.back().t);
        data.wheels.push_back({time, number(fields[1]), number(fields[2])});
      }
      if (imu) {
        if (!gyroTime.empty())
          gd.push_back(time - gyroTime.back());
        gyroTime.push_back(time);
        gyro.push_back(number(fields[3]));
      }
    } catch (const runtime_error &e) {
      throw runtime_error(std::string(path) + ":" + std::to_string(n) + ": " +
                          e.what());
    }
  }
  if (f.bad())
    throw runtime_error(std::string("error reading ") + path);
  checkClock(ed, o.window);
  checkClock(gd, o.window);
  // Every lag candidate is scored over exactly the same gyro intervals.
  auto first = std::lower_bound(gyroTime.begin(), gyroTime.end(),
                                data.wheels.front().t + o.maxLag);
  size_t start = first - gyroTime.begin();
  double yaw = 0;
  for (size_t i = start + 1;
       i < gyro.size() && gyroTime[i] <= data.wheels.back().t - o.maxLag; i++) {
    yaw += (gyroTime[i] - gyroTime[i - 1]) * .5 * (gyro[i - 1] + gyro[i]);
    double dt = gyroTime[i] - gyroTime[start];
    if (dt >= o.window * (1. - 1e-10)) {
      data.intervals.push_back({gyroTime[start], gyroTime[i], yaw / dt});
      start = i;
      yaw = 0;
    }
  }
  if (data.intervals.size() < (train ? 24u : 2u))
    throw runtime_error("insufficient overlapping gyro and wheel windows");
  return data;
}

Encoder interpolate(const Data &data, double t) {
  auto hi = std::lower_bound(
      data.wheels.begin() + 1, data.wheels.end(), t,
      [](const Encoder &e, double time) { return e.t < time; });
  if (hi == data.wheels.end())
    hi--;
  auto lo = hi - 1;
  double u = std::clamp((t - lo->t) / (hi->t - lo->t), 0., 1.);
  return {t, lo->left + u * (hi->left - lo->left),
          lo->right + u * (hi->right - lo->right)};
}
struct Equation {
  double l, r, y;
};
using Equations = std::vector<Equation>;
Equations equations(const Data &data, double lag) {
  Equations rows;
  Encoder current = interpolate(data, data.intervals.front().start - lag);
  for (auto &w : data.intervals) {
    auto next = interpolate(data, w.end - lag);
    const double dt = w.end - w.start;
    rows.push_back({(current.left - next.left) / dt,
                    (next.right - current.right) / dt, w.rate});
    current = next;
  }
  return rows;
}
struct Fit {
  double l = 0, r = 0, bias = 0, lag = 0;
  double score = std::numeric_limits<double>::infinity();
  double error(Equation v) const { return l * v.l + r * v.r + bias - v.y; }
};
// Weighted centering removes the intercept. Reject almost collinear wheel
// velocities rather than silently resolving unobservable scales by a prior.
bool solve(const Equations &rows, const Vec &weight, Fit &fit) {
  double sum = 0, l = 0, r = 0, y = 0;
  for (size_t i = 0; i < rows.size(); i++) {
    double w = weight[i];
    sum += w;
    l += w * rows[i].l;
    r += w * rows[i].r;
    y += w * rows[i].y;
  }
  if (!(sum > 0))
    return false;
  l /= sum;
  r /= sum;
  y /= sum;
  double ll = 0, rr = 0, lr = 0, ly = 0, ry = 0;
  for (size_t i = 0; i < rows.size(); i++) {
    double a = rows[i].l - l, b = rows[i].r - r, c = rows[i].y - y,
           w = weight[i];
    ll += w * a * a;
    rr += w * b * b;
    lr += w * a * b;
    ly += w * a * c;
    ry += w * b * c;
  }
  double det = ll * rr - lr * lr;
  if (!(det > 1e-4 * ll * rr && std::min(ll, rr) > 1e-8 * std::max(ll, rr)))
    return false;
  fit.l = (rr * ly - lr * ry) / det;
  fit.r = (ll * ry - lr * ly) / det;
  fit.bias = y - l * fit.l - r * fit.r;
  return std::isfinite(fit.bias) && std::isfinite(fit.l) &&
         std::isfinite(fit.r);
}
double trimmedRms(Vec v) {
  // Least noisy 90% only for lag selection. Reported errors use all windows.
  size_t count = v.size() * 9 / 10;
  std::nth_element(v.begin(), v.begin() + count, v.end());
  double sum = 0;
  for (size_t i = 0; i < count; i++)
    sum += v[i] * v[i];
  return std::sqrt(sum / count);
}
Fit evaluateLag(const Data &data, double lag) {
  auto rows = equations(data, lag);
  Vec error(rows.size()), weights(rows.size(), 1), limit(rows.size());
  Fit result;
  for (size_t i = 0; i < rows.size(); i++)
    limit[i] = std::hypot(rows[i].l, rows[i].r);
  double cap = quantile(limit, .9) * 2;
  if (!(cap > 0))
    return {};
  for (size_t i = 0; i < rows.size(); i++) {
    // Bound leverage from a few isolated encoder glitches.
    double ratio = limit[i] > cap ? cap / limit[i] : 1.;
    weights[i] = limit[i] = ratio * ratio;
  }
  for (int pass = 0; pass < 20; pass++) {
    Fit prior = result;
    if (!solve(rows, weights, result))
      return {};
    for (size_t i = 0; i < rows.size(); i++)
      error[i] = abs(result.error(rows[i]));
    if (std::max({abs(prior.l - result.l), abs(prior.r - result.r),
                  abs(prior.bias - result.bias)}) < 1e-11)
      break;
    double threshold = std::max(1e-10, 1.345 * quantile(error, .5) / .67448975);
    for (size_t i = 0; i < rows.size(); i++)
      weights[i] =
          limit[i] * std::min(1., threshold / std::max(error[i], threshold));
  }
  result.lag = lag;
  result.score = trimmedRms(error);
  return result;
}
Fit fit(const Data &data, const Options &o) {
  Vec gyro;
  for (auto &w : data.intervals)
    gyro.push_back(w.rate);
  double median = quantile(gyro, .5);
  for (double &x : gyro)
    x = abs(x - median);
  double spread = trimmedRms(gyro);
  if (!(std::isfinite(spread) && spread > .005))
    throw runtime_error("need changing yaw rates");
  auto validate = [&](const Fit &result) {
    if (!std::isfinite(result.score))
      throw runtime_error("insufficient independent wheel motion");
    if (!(result.l > 0 && result.r > 0))
      throw runtime_error("check encoder and gyro signs");
    if (result.score > .5 * spread)
      throw runtime_error(
          "training mismatch: check timing, wheel slip or gyro alignment");
    return result;
  };
  if (o.fixed)
    return validate(evaluateLag(data, o.lag));
  const int half = int(std::clamp(
      std::ceil(o.maxLag / std::min(.005, o.window / 12)), 16., 300.));
  double h = o.maxLag / half;
  Fit best;
  std::vector<Fit> profile;
  for (int i = -half; i <= half; i++) {
    auto candidate = evaluateLag(data, i * h);
    profile.push_back(candidate);
    if (candidate.score < best.score)
      best = candidate;
  }
  validate(best);
  auto ambiguous = runtime_error("ambiguous delay: vary yaw acceleration or "
                                 "supply an independently known --lag");
  if (abs(best.lag) >= o.maxLag - .5 * h)
    throw runtime_error("delay at search boundary; check clocks and --max-lag");
  // Zoom on the best coarse cell without using the held-out measurements.
  for (int step = 0; step < 5; step++) {
    double center = best.lag;
    for (int i = -4; i <= 4; i++) {
      auto candidate = evaluateLag(
          data, std::clamp(center + i * h * .25, -o.maxLag, o.maxLag));
      if (candidate.score < best.score)
        best = candidate;
    }
    h *= .25;
  }
  if (abs(best.lag) >= o.maxLag - h)
    throw runtime_error("delay at search boundary");
  double radius = std::min(o.maxLag / 3, .05);
  for (const auto &v : profile)
    if (abs(v.lag - best.lag) > radius && v.score <= best.score * 1.05 + 1e-5)
      throw ambiguous;
  return validate(best);
}
bool identical(const Data &a, const Data &b) {
  // Also catch a literal copy, even when the paths or time origins differ.
  if (a.wheels.size() != b.wheels.size() ||
      a.intervals.size() != b.intervals.size())
    return false;
  for (size_t i = 0; i < a.wheels.size(); i++) {
    auto x = a.wheels[i], y = b.wheels[i];
    if (x.left != y.left || x.right != y.right || x.t != y.t)
      return false;
  }
  for (size_t i = 0; i < a.intervals.size(); i++) {
    auto x = a.intervals[i], y = b.intervals[i];
    if (x.start != y.start || x.end != y.end || x.rate != y.rate)
      return false;
  }
  return true;
}
void report(const char *split, const Data &data, const Fit &fit, double track) {
  auto aligned = equations(data, fit.lag);
  auto raw = equations(data, 0.);
  double rate = 0, base = 0, yaw = 0, angle = 0, dtSum = 0;
  for (size_t i = 0; i < aligned.size(); i++) {
    double dt = data.intervals[i].end - data.intervals[i].start;
    double e = fit.error(aligned[i]);
    double init = .5 * (fit.l + fit.r) * (raw[i].l + raw[i].r) - raw[i].y;
    dtSum += dt;
    rate += e * e * dt;
    base += init * init * dt;
    angle += dt * e;
    yaw += dt * angle * angle;
  }
  if (!std::isfinite(base + rate + yaw) || !std::isfinite(fit.l / fit.r) ||
      !std::isfinite(track * std::max(fit.l, fit.r)))
    throw runtime_error("nonfinite errors");
  std::cout << split << ',' << aligned.size() << ',' << fit.lag << ','
            << fit.bias << ',' << fit.l << ',' << fit.r << ',' << fit.l / fit.r;
  if (track > 0)
    std::cout << ',' << track << ',' << fit.l * track << ',' << fit.r * track;
  else
    std::cout << ",,,";
  std::cout << ',' << std::sqrt(base / dtSum) << ',' << std::sqrt(rate / dtSum)
            << ',' << std::sqrt(yaw / dtSum) << ',' << angle << '\n';
}
} // namespace
int main(int argc, char **argv) try {
  if (argc == 2 && std::string(argv[1]) == "--help") {
    std::cout << usage << '\n';
    return 0;
  }
  if (argc < 3)
    throw runtime_error(usage);
  auto o = options(argc, argv);
  auto train = read(argv[1], o, true);
  if (std::filesystem::equivalent(argv[1], argv[2]))
    throw runtime_error("separate train and test files required");
  const Fit p = fit(train, o);
  double track = o.track;
  if (o.distance != 0) {
    double dl = p.l * o.leftTurn, dr = p.r * o.rightTurn;
    if (abs(dl - dr) > .10)
      throw runtime_error("straight anchor has excessive predicted turning");
    track = o.distance / (.5 * (dl + dr));
    if (!std::isfinite(track) || track <= 0)
      throw runtime_error("invalid straight anchor");
  }
  auto test = read(argv[2], o, false);
  if (identical(train, test))
    throw runtime_error("identical calibration and validation records");
  std::cout << std::setprecision(12)
            << "split,windows,lag_s,bias_rad_s,left_over_track,right_over_"
               "track,left_over_right,track_m,left_m,right_m,raw_rate_rmse_rad_"
               "s,rate_rmse_rad_s,yaw_rmse_rad,final_error_rad\n";
  report("train", train, p, track);
  report("test", test, p, track);
  return 0;
} catch (const std::exception &e) {
  std::cerr << "gyro_drive_id: " << e.what() << '\n';
  return 1;
}
