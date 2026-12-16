//
// ROS-free driver for x (fork extension, see README.md "Using x as a library").
//
// Runs xVIO / EKLT-VIO / HASTE-VIO on a dataset in the text format of the Event-Camera Dataset
// (Mueggler et al., IJRR 2017; one folder per sequence):
//   events.txt       t x y polarity
//   imu.txt          t ax ay az gx gy gz          (m/s^2, rad/s)
//   images.txt       t relative/path.png          (optional, needed for frame-based frontends)
//   groundtruth.txt  t px py pz qx qy qz qw        (optional, copied to gt.csv)
// and writes pose.csv / gt.csv in the same format as x_evaluate's evaluate (ROS) binary, so that
// tools/haste_event_detection/eval_traj.py can evaluate both.
//
// Usage:
//   run_dataset --params params.yaml --data DIR --output OUT [--frontend HASTE|XVIO|EKLT]
//               [--time_offset S] [--event_packet_s 0.035] [--from T] [--to T]
//               [--tracker haste|haste-per-patch|centroid|grid-centroid] [--event_logs]
//
// --tracker (HASTE frontend; --patch_tracker is an alias, haste-factory an alias of haste-per-patch):
//   haste            default: the original HASTE behind the multi-track interface (x::makeHasteTrackManager)
//   haste-per-patch  the same HASTE trackers as per-seed objects (x::makeHastePatchTracker + PerPatchTrackManager);
//                    must reproduce `haste` bit-identically
//   centroid         toy per-seed tracker (centroid_patch_tracker.h)
//   grid-centroid    the same toy rule as a multi-track tracker with a spatial grid
//                    (grid_centroid_track_manager.h); must reproduce `centroid` bit-identically
// haste and haste-per-patch need libx built with X_WITH_ORIGINAL_HASTE=ON.
//
// Messages are processed in order of availability: IMU samples and images at their timestamp, event packets
// (fixed duration --event_packet_s, as the 35 ms packets of the ECD rosbags) at the timestamp of their last event;
// ties: IMU, then image, then events.

#include <x/vio/parameter_loader.h>
#include <x/vio/abstract_vio.h>
#include <x/vio/vio.h>
#include <x/eklt/types.h>
#include <x/eklt/eklt_vio.h>
#include <x/haste/haste_vio.h>
#if X_WITH_ORIGINAL_HASTE
#include <x/haste/haste_track_manager.h>
#endif
#include <x/common/csv_writer.h>

#include "centroid_patch_tracker.h"
#include "grid_centroid_track_manager.h"

#include <opencv2/imgcodecs.hpp>
#include <yaml-cpp/yaml.h>

#include <cstdio>
#include <cstdlib>
#include <algorithm>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

namespace {

  struct Args {
    std::string params, data, output, frontend = "HASTE", patch_tracker = "haste";
    double time_offset = 0.0, event_packet_s = 0.035;
    // finite sentinels: the examples may be compiled with x's -ffinite-math-only flags
    double from = std::numeric_limits<double>::lowest(), to = std::numeric_limits<double>::max();
    bool event_logs = false;
  };

  [[noreturn]] void usage(const char *argv0) {
    std::cerr << "usage: " << argv0 << " --params P.yaml --data DIR --output OUT [--frontend HASTE|XVIO|EKLT]"
              << " [--time_offset S] [--event_packet_s S] [--from T] [--to T]"
              << " [--tracker haste|haste-per-patch|centroid|grid-centroid] [--event_logs]" << std::endl;
    std::exit(1);
  }

  Args parseArgs(int argc, char **argv) {
    Args a;
    for (int i = 1; i < argc; ++i) {
      const std::string k = argv[i];
      auto next = [&]() -> std::string { if (i + 1 >= argc) usage(argv[0]); return argv[++i]; };
      if (k == "--params") a.params = next();
      else if (k == "--data") a.data = next();
      else if (k == "--output") a.output = next();
      else if (k == "--frontend") a.frontend = next();
      else if (k == "--tracker" || k == "--patch_tracker") a.patch_tracker = next();
      else if (k == "--time_offset") a.time_offset = std::stod(next());
      else if (k == "--event_packet_s") a.event_packet_s = std::stod(next());
      else if (k == "--from") a.from = std::stod(next());
      else if (k == "--to") a.to = std::stod(next());
      else if (k == "--event_logs") a.event_logs = true;
      else usage(argv[0]);
    }
    if (a.params.empty() || a.data.empty() || a.output.empty())
      usage(argv[0]);
    return a;
  }

  std::vector<std::vector<double>> readNumericFile(const std::string &path, size_t cols) {
    std::vector<std::vector<double>> rows;
    std::ifstream f(path);
    std::string line;
    while (std::getline(f, line)) {
      if (line.empty() || line[0] == '#')
        continue;
      std::istringstream ss(line);
      std::vector<double> r(cols);
      for (auto &v : r) ss >> v;
      if (ss)
        rows.push_back(std::move(r));
    }
    return rows;
  }

  // Streams events.txt in packets of fixed duration.
  class EventPacketReader {
  public:
    EventPacketReader(const std::string &path, double offset, double packet_s, int width, int height)
      : f_(std::fopen(path.c_str(), "r")), offset_(offset), packet_s_(packet_s), width_(width), height_(height) {
      if (!f_) throw std::runtime_error("cannot open " + path);
      has_pending_ = readOne(pending_);
    }
    ~EventPacketReader() { if (f_) std::fclose(f_); }

    // next packet: events with ts in [start, start + packet_s), start = ts of its first event
    bool next(x::EventArray::Ptr &out) {
      if (!has_pending_) return false;
      std::vector<x::Event> evs;
      const double start = pending_.ts;
      while (has_pending_ && pending_.ts < start + packet_s_) {
        evs.push_back(pending_);
        has_pending_ = readOne(pending_);
      }
      out = std::make_shared<x::EventArray>(seq_++, height_, width_, evs);
      return true;
    }

  private:
    bool readOne(x::Event &e) {
      double t; int x, y, p;
      if (std::fscanf(f_, "%lf %d %d %d", &t, &x, &y, &p) != 4) return false;
      e = x::Event(static_cast<uint16_t>(x), static_cast<uint16_t>(y), t + offset_, p != 0);
      return true;
    }

    FILE *f_;
    double offset_, packet_s_;
    int width_, height_;
    unsigned seq_ = 0;
    bool has_pending_ = false;
    x::Event pending_;
  };

  using PoseCsv = x::CsvWriter<std::string, double, double, double, double, double, double, double, double>;
  using GTCsv = x::CsvWriter<double, double, double, double, double, double, double, double>;

  void addPose(PoseCsv &csv, const std::string &modality, const x::State &s) {
    // same columns as addPose() in x_evaluate/test/evaluate.cpp
    csv.addRow(modality, s.getTime(),
               s.getPosition().x(), s.getPosition().y(), s.getPosition().z(),
               s.getOrientation().x(), s.getOrientation().y(), s.getOrientation().z(), s.getOrientation().w());
  }

  int run(x::AbstractVio &vio, const Args &a, const x::Params &params) {
    PoseCsv pose_csv(a.output + "/pose.csv", {"update_modality", "t", "estimated_p_x", "estimated_p_y",
                                               "estimated_p_z", "estimated_q_x", "estimated_q_y", "estimated_q_z",
                                               "estimated_q_w"});

    const auto imu = readNumericFile(a.data + "/imu.txt", 7);
    if (imu.empty()) { std::cerr << "no IMU data" << std::endl; return 1; }

    // images.txt: "t path"
    std::vector<std::pair<double, std::string>> images;
    {
      std::ifstream f(a.data + "/images.txt");
      double t; std::string p;
      while (f >> t >> p) images.emplace_back(t + a.time_offset, p);
    }

    // ground truth -> gt.csv (same columns as x_evaluate)
    {
      const auto gt = readNumericFile(a.data + "/groundtruth.txt", 8);
      if (!gt.empty()) {
        GTCsv gt_csv(a.output + "/gt.csv", {"t", "p_x", "p_y", "p_z", "q_x", "q_y", "q_z", "q_w"});
        for (const auto &r : gt)
          gt_csv.addRow(r[0] + a.time_offset, r[1], r[2], r[3], r[4], r[5], r[6], r[7]);
      }
    }

    vio.setUp(params);

    // fork extension: choose the tracker of the HASTE frontend (after setUp, before any measurement)
    if (auto *haste_vio = dynamic_cast<x::HASTEVIO *>(&vio)) {
      auto &tracker = haste_vio->getHasteTracker();
      const std::string &k = a.patch_tracker;
      if (k == "haste") {
#if !X_WITH_ORIGINAL_HASTE
        std::cerr << "libx was built without the original HASTE (X_WITH_ORIGINAL_HASTE=OFF): choose another --tracker"
                  << std::endl;
        return 1;
#endif
        // default tracker, nothing to do
      } else if (k == "haste-per-patch" || k == "haste-factory") {
#if X_WITH_ORIGINAL_HASTE
        tracker.setPatchTrackerFactory(&x::makeHastePatchTracker);
#else
        std::cerr << "libx was built without the original HASTE (X_WITH_ORIGINAL_HASTE=OFF)" << std::endl;
        return 1;
#endif
      } else if (k == "centroid") {
        tracker.setPatchTrackerFactory(
          [](double t, double x, double y, double theta, const x::Params &) -> x::EventPatchTrackerPtr {
            return std::make_shared<CentroidPatchTracker>(t, x, y, theta);
          });
      } else if (k == "grid-centroid") {
        tracker.setTrackManager(std::make_shared<GridCentroidTrackManager>());
      } else {
        std::cerr << "unknown --tracker " << k << std::endl;
        return 1;
      }
#if X_WITH_ORIGINAL_HASTE
      std::cerr << "HASTE frontend tracker: " << k << " (original HASTE: " << x::originalHasteSource() << ")"
                << std::endl;
#else
      std::cerr << "HASTE frontend tracker: " << k << " (libx built without the original HASTE)" << std::endl;
#endif
    }

    const double t_init = std::max(imu.front()[0] + a.time_offset, a.from);
    std::cerr << "Initializing at time " << std::setprecision(17) << t_init << std::endl;
    vio.initAtTime(t_init);

    EventPacketReader events(a.data + "/events.txt", a.time_offset, a.event_packet_s, params.img_width,
                             params.img_height);
    x::EventArray::Ptr packet;
    bool has_packet = vio.doesProcessEvents() && events.next(packet);

    size_t i_imu = 0, i_img = 0;
    unsigned imu_seq = 0;
    bool filter_initialized = false;
    size_t n_imu = 0, n_img = 0, n_ev = 0;
    const double inf = std::numeric_limits<double>::max();  // "no more messages" (finite, see Args)

    while (true) {
      const double t_imu = i_imu < imu.size() ? imu[i_imu][0] + a.time_offset : inf;
      const double t_img = i_img < images.size() ? images[i_img].first : inf;
      const double t_ev = has_packet ? packet->events.back().ts : inf;
      const double t = std::min({t_imu, t_img, t_ev});
      if (t == inf || t > a.to)
        break;

      x::State state;
      std::string modality;
      if (t_imu == t) {
        const auto &r = imu[i_imu++];
        if (t >= a.from) {
          state = vio.processImu(t, imu_seq++, x::Vector3(r[4], r[5], r[6]), x::Vector3(r[1], r[2], r[3]));
          modality = "IMU";
          ++n_imu;
        }
      } else if (t_img == t) {
        const auto &im = images[i_img++];
        if (t >= a.from) {
          cv::Mat img = cv::imread(a.data + "/" + im.second, cv::IMREAD_GRAYSCALE);
          if (img.empty() || img.rows != params.img_height || img.cols != params.img_width) {
            std::cerr << "skipping image " << im.second << std::endl;
            continue;
          }
          x::TiledImage image(img, t, static_cast<unsigned>(i_img - 1), params.n_tiles_h, params.n_tiles_w,
                              params.max_feat_per_tile);
          x::TiledImage feature_img(image);
          state = vio.processImageMeasurement(t, static_cast<unsigned>(i_img - 1), image, feature_img);
          modality = "Image";
          ++n_img;
        }
      } else {
        if (t >= a.from) {
          x::TiledImage tracker_img, feature_img;
          state = vio.processEventsMeasurement(packet, tracker_img, feature_img);
          modality = "Events";
          ++n_ev;
        }
        has_packet = events.next(packet);
      }

      if (!filter_initialized && vio.isInitialized())
        filter_initialized = true;
      if (!modality.empty() && filter_initialized)
        addPose(pose_csv, modality, state);
    }

    std::cerr << "Processed " << n_imu << " IMU, " << n_img << " image and " << n_ev << " event messages"
              << std::endl;
    return 0;
  }

}  // namespace

int main(int argc, char **argv) {
  const Args a = parseArgs(argc, argv);

  // parameter loading without ROS, as in x_evaluate/test/evaluate.cpp
  YAML::Node config = YAML::LoadFile(a.params);
  x::ParameterLoader loader;
  x::Params params;
  const bool ok = loader.loadXParams(params, [config](const std::string &key, auto &par) -> bool {
    if (config[key].IsDefined()) {
      par = config[key].as<std::remove_reference_t<decltype(par)>>();
      return true;
    }
    return false;
  });
  if (!ok) {
    std::cerr << "Reading config '" << a.params << "' failed" << std::endl;
    return 1;
  }

  std::string mkdir = "mkdir -p '" + a.output + "'";
  if (std::system(mkdir.c_str()) != 0) return 1;

  auto xvio_logger = std::make_shared<x::XVioPerformanceLogger>(a.output, false, false);
  x::EventsPerformanceLoggerPtr events_logger;
  if (a.event_logs)  // per-event timing and track logs (large), plus HASTE detection/initialization logs
    events_logger = std::make_shared<x::EventsPerformanceLogger>(a.output);

  if (a.frontend == "XVIO") {
    x::VIO vio(xvio_logger);
    return run(vio, a, params);
  } else if (a.frontend == "EKLT") {
    x::EKLTVIO vio(xvio_logger, events_logger, nullptr);
    return run(vio, a, params);
  } else if (a.frontend == "HASTE") {
    x::HASTEVIO vio(xvio_logger, events_logger);
    return run(vio, a, params);
  }
  std::cerr << "unknown frontend " << a.frontend << std::endl;
  return 1;
}
