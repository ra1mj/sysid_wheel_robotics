#include "imu.hpp"
#include <cmath>
#include <filesystem>
#include <iostream>
#include <stdexcept>
using namespace std;
using namespace imu;
namespace {
const char *help = R"(imu_id bias static.csv profile.csv
imu_id detect raw.csv means.csv > poses.csv
imu_id self train.csv test.csv profile.csv    (pre-calibrated acceleration)
imu_id fit raw.csv segments.csv profile.csv [--static-only] [--temperature] [--g-sensitivity] [--gravity 9.80665]
imu_id transitions profile.csv raw.csv poses.csv
imu_id evaluate profile.csv raw.csv segments.csv [--gravity 9.80665]
imu_id apply profile.csv raw.csv corrected.csv
Raw header: time,ax,ay,az,gx,gy,gz[,temperature] in s, m/s², rad/s, °C
Segments: kind,first,end,x,y,z. Zero-based [first,end), pose unit direction,
turn integrated angle (rad, single axis), rate known angular velocity (rad/s).
)";
void protect(const string &output, initializer_list<string> inputs) {
  if (filesystem::exists(output))
    for (auto &path : inputs)
      if (filesystem::equivalent(path, output))
        throw runtime_error("output would overwrite input");
}
} // namespace
int main(int argc, char **argv) try {
  if (argc == 2 && string(argv[1]) == "--help") {
    cout << help;
    return 0;
  }
  if (argc < 4)
    throw runtime_error(help);
  string cmd = argv[1];
  if (cmd == "bias" && argc == 4) {
    protect(argv[3], {argv[2]});
    auto p = biasOnly(load(argv[2]));
    save(p, argv[3]);
    return 0;
  }
  if (cmd == "detect" && argc == 4) {
    protect(argv[3], {argv[2]});
    detect(load(argv[2]), argv[3]);
    return 0;
  }
  if (argc < 5)
    throw runtime_error(help);
  if (cmd == "self" && argc == 5) {
    protect(argv[4], {argv[2], argv[3]});
    if (filesystem::equivalent(argv[2], argv[3]))
      throw runtime_error(
          "separate self-calibration train and test logs required");
    auto profile = selfCalibration(load(argv[2]), load(argv[3]));
    save(profile, argv[4]);
    return 0;
  }
  if (cmd == "apply" && argc == 5) {
    protect(argv[4], {argv[2], argv[3]});
    auto log = load(argv[3]);
    imu::apply(loadProfile(argv[2]), log);
    exportLog(log, argv[4]);
    return 0;
  }
  if (cmd == "transitions" && argc == 5) {
    auto log = load(argv[3]);
    auto refs = segments(log, argv[4]);
    auto corrected = log;
    imu::apply(loadProfile(argv[2]), corrected);
    cout.precision(12);
    transitions(log, corrected, refs);
    return 0;
  }
  if (cmd != "fit" && cmd != "evaluate")
    throw runtime_error(help);
  bool fitMode = cmd == "fit", thermal = false, coupling = false,
       staticOnly = false;
  double g = 9.80665;
  for (int i = 5; i < argc; i++) {
    string flag = argv[i];
    if (flag == "--static-only" && fitMode)
      staticOnly = true;
    else if (flag == "--temperature" && fitMode)
      thermal = true;
    else if (flag == "--g-sensitivity" && fitMode)
      coupling = true;
    else if (flag == "--gravity" && i + 1 < argc) {
      size_t pos;
      string value = argv[++i];
      g = stod(value, &pos);
      if (pos != value.size() || !isfinite(g) || g <= 0)
        throw runtime_error("invalid gravity");
    } else
      throw runtime_error(help);
  }
  auto log = load(argv[fitMode ? 2 : 3]);
  if (thermal && !log.temperature)
    throw runtime_error("temperature column required");
  auto references = [&](bool checkMotion) {
    auto refs = segments(log, argv[fitMode ? 3 : 4], checkMotion);
    for (auto &s : refs)
      if (s.kind == "pose")
        for (auto &x : s.target)
          x *= g;
    return refs;
  };
  auto before = references(true);
  auto p = fitMode ? fit(before, thermal, coupling, staticOnly)
                   : loadProfile(argv[2]);
  imu::apply(p, log);
  auto after = references(false);
  if (fitMode) {
    protect(argv[4], {argv[2], argv[3]});
    save(p, argv[4]);
    cerr << "training residuals only, evaluate on separate data\n";
  }
  cout.precision(12);
  evaluate(before, after);
  return 0;
} catch (const exception &e) {
  cerr << "imu_id: " << e.what() << '\n';
  return 1;
}
