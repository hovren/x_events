// ROS-free smoke test of the x library API used by x_evaluate/test/evaluate.cpp: set up HASTEVIO from a params yaml
// plus event-based detection, then feed a static IMU and a synthetic moving-square event stream.
#include <x/haste/haste_vio.h>
#include <x/vio/parameter_loader.h>
#include <yaml-cpp/yaml.h>
#include "centroid_patch_tracker.h"
#include "grid_centroid_track_manager.h"
#include <iostream>
#include <algorithm>
#include <cmath>

int main(int argc, char **argv) {
  if (argc < 2) {
    std::cerr << "usage: " << argv[0] << " params.yaml [haste|centroid|grid-centroid] (e.g. x_evaluate/params_rpg_davis.yaml)"
              << std::endl;
    return 1;
  }
  // same yaml loading as x_evaluate/test/evaluate.cpp (main), without ROS
  YAML::Node config = YAML::LoadFile(argv[1]);
  x::ParameterLoader l;
  x::Params params;
  bool ok = l.loadXParams(params, [config](const std::string &key, auto &par) -> bool {
    if (config[key].IsDefined()) {
      par = config[key].as<std::remove_reference_t<decltype(par)>>();
      return true;
    }
    return false;
  });
  if (!ok) { std::cerr << "param loading failed" << std::endl; return 1; }
  params.haste_event_detection = true;
  params.haste_det_min_events = 500;

  x::HASTEVIO vio;
  vio.setUp(params);
  // fork extension: the default tracker is the original HASTE; without it (X_WITH_ORIGINAL_HASTE=OFF) or on request,
  // use one of the toy trackers from the examples
  std::string tracker = argc > 2 ? argv[2] : (X_WITH_ORIGINAL_HASTE ? "haste" : "grid-centroid");
  if (tracker == "grid-centroid") {
    vio.getHasteTracker().setTrackManager(std::make_shared<GridCentroidTrackManager>());
  } else if (tracker == "centroid") {
    vio.getHasteTracker().setPatchTrackerFactory(
      [](double t, double x, double y, double theta, const x::Params &) -> x::EventPatchTrackerPtr {
        return std::make_shared<CentroidPatchTracker>(t, x, y, theta);
      });
  } else if (tracker != "haste") {
    std::cerr << "unknown tracker " << tracker << std::endl;
    return 1;
  }
  std::cout << "tracker: " << tracker << std::endl;
  vio.initAtTime(1.0);

  // A filled 40x40 square moving diagonally at (100, 60) px/s: whenever its rounded position changes, every pixel
  // whose inside/outside state flips emits an event (polarity: becomes dark = false).
  const double t0 = 1.0;
  unsigned seq = 0;
  auto inside = [](int x, int y, int sx, int sy) { return x >= sx && x < sx + 40 && y >= sy && y < sy + 40; };
  int px = -1, py = -1;
  for (int k = 0; k < 800; ++k) {           // 0.8 s, IMU at 1 kHz, one event packet per ms
    const double t = t0 + k * 1e-3;
    vio.processImu(t, seq++, x::Vector3::Zero(), -params.g);
    auto arr = std::make_shared<x::EventArray>();
    arr->height = params.img_height; arr->width = params.img_width;
    const int sx = static_cast<int>(std::lround(60 + 100 * (t - t0)));
    const int sy = static_cast<int>(std::lround(50 + 60 * (t - t0)));
    if (px >= 0 && (sx != px || sy != py)) {
      int n = 0;
      for (int y = std::min(sy, py); y < std::max(sy, py) + 40; ++y)
        for (int x = std::min(sx, px); x < std::max(sx, px) + 40; ++x) {
          const bool a = inside(x, y, px, py), b = inside(x, y, sx, sy);
          if (a != b)
            arr->events.emplace_back(static_cast<uint16_t>(x), static_cast<uint16_t>(y), t + (n++ % 100) * 1e-5, !b);
        }
      std::sort(arr->events.begin(), arr->events.end(), [](const x::Event &e1, const x::Event &e2) { return e1.ts < e2.ts; });
    }
    px = sx; py = sy;
    if (arr->events.empty())
      continue;
    x::TiledImage tracker_img, feature_img;
    vio.processEventsMeasurement(arr, tracker_img, feature_img);
  }
  std::cout << "smoke test finished, filter initialized: " << vio.isInitialized() << std::endl;
  return 0;
}
