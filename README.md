# Fork: event-based feature detection for HASTE-VIO

This fork of [jpl-x/x_events](https://github.com/jpl-x/x_events) (branch `events`, base commit `fe2facf`) can be
built and used as a plain CMake library without ROS (see [below](#using-x-as-a-library-no-ros)), lets you replace
HASTE's per-patch tracker (see [below](#replacing-the-haste-tracker)), and lets the
HASTE-VIO frontend run **without APS frames**. New features come from an **event-based detector that works on a time
window of past events** (default 50 ms), and HASTE builds each template itself from the events *after* the seed
(non-centred, future-only initialization). An [eFAST](#references) corner detector serves as a stand-in for your own
detector. All stock behaviour is unchanged unless the new parameters are set.

Integration notes for plugging in your own detector and tracker (architecture, contracts, pitfalls, commands,
baselines, verification checklist): [`INTEGRATION.md`](INTEGRATION.md).
Plan for a HASTE variant that keeps all tracks in one object: [`MULTI_TRACK_TRACKER.md`](MULTI_TRACK_TRACKER.md).

## Changes

| # | Change | Where |
|---|--------|-------|
| 1 | **Per-event hook** `virtual void onEvent(const Event&)` in `AsyncFeatureTracker`, called at the top of the per-event loop in `processEvents()` before the patches are updated. | `include/x/eklt/async_feature_tracker.h`, `src/x/eklt/async_feature_tracker.cpp` |
| 2 | **Frame-free mode** `setFrameFree()`: drops the "no image yet" gate in `processEvents()`, skips the image-buffer stepping (`updateFirstImageBeforeTime`, `onNewImageReceived`), never calls `onInit()`, keeps only the latest frame for visualization, and returns a blank image from `getCurrentImage()` if no frame was received. Enabled by `haste_event_detection: true`. | same |
| 3 | **Slot pool on the first event**: `haste_max_corners` patches are created, all marked lost. The pool is never resized, because `discardPatch()` stores indices derived from addresses. | `HasteTracker::onEvent`, `src/x/haste/haste_tracker.cpp` |
| 4 | **Detection window buffer**: a `std::deque<Event>` of the last `haste_det_window_s` seconds (default 0.05). | `HasteTracker::onEvent` |
| 5 | **Refill trigger** in `onPostEvent()`. Uses the stock rule `#lost > haste_max_corners - haste_min_corners` (as in `HasteTracker::onNewImageReceived`), and additionally requires a full window, a rate limit (`haste_det_min_interval_s`) and a minimum event count (`haste_det_min_events`). | `HasteTracker::onPostEvent`, `needsNewFeatures` |
| 6 | **New features**: for each detection `f`, a lost slot gets `patch.reset(f.pt, f.t)` and `createHypothesisTracker(f.t, f.pt.x, f.pt.y, 0)`. HASTE then initializes from the next `kEventWindowSize` = 97 in-patch events with `ts >= f.t`. The constant is 1 + 2·⌊`kTextureFactor`·31²/2⌋ with `kTextureFactor` = 0.1 (`x/haste/tracking/hypothesis_tracker.hpp`, lines 38–43; guarded by a `static_assert`). See also `HypothesisPatchTracker::pushEvent`/`initializeTracker` in `x/haste/tracking/hypothesis_tracker_impl.hpp`. **Correction:** an earlier version of this README said 193 and attributed it to a commented-out `types.hpp`. In fact 193 is the window of *upstream* HASTE, which uses `kTextureFactor` = 0.2 in its live code (github.com/ialzugaray/haste, commit 955c80a, `include/haste/tracking/hypothesis_tracker.hpp`, line 38). The vendored copy is a JPL-modified HASTE with 0.1 (and `Scalar = double` instead of `float`). | `HasteTracker::detectAndSeedFeatures` |
| 7 | **"Fix A"** (`haste_fix_init_track`): `HastePatch::haste_running_` marks whether HASTE has produced a state. On the first `kStateEvent` the track is *reset* to the HASTE state instead of appended to. Without this, `(t_seed, seed) → (t_init, seed)` forms a stationary segment, and the interpolator (`AsyncFeatureInterpolator`, needs ≥ 2 track points) turns it into a zero-flow measurement. Applies to frame-based seeding too. | `include/x/haste/haste_patch.h`, `HasteTracker::updatePatch` |
| 8 | **Initialization timeout** (`haste_init_timeout_s`): a seed that HASTE has not initialized within this time is discarded and its slot freed. | `HasteTracker::updatePatch` |
| 9 | **Logging**: `haste_detections.csv` (one row per detection) and `haste_feature_events.csv` (`seed` / `init` with seed→init latency / `timeout` / `lost` with track lifetime) in the output folder, plus a one-line summary on exit. | `include/x/eklt/types.h` (`EventsPerformanceLogger`) |
| 10 | **Optional trigger on running patches** (`haste_det_min_running`): also detect if fewer patches than this have a running HASTE state. | `HasteTracker::needsNewFeatures` |
| 11 | **Pluggable detector interface** `EventFeatureDetector` plus factory, and the **eFAST stand-in** `EfastDetector`. | `include/x/haste/event_feature_detector.h`, `include/x/haste/efast_detector.h`, `src/x/haste/{event_feature_detector,efast_detector}.cpp` |
| 12 | Evaluation and build tooling. | `tools/haste_event_detection/`, `tools/build/` |
| 13 | **Pluggable per-patch tracker**: `EventPatchTracker` interface. The vendored HASTE is the default, wrapped by `HasteEventPatchTracker`. `HasteTracker::setPatchTrackerFactory()` replaces it, and `HASTEVIO::getHasteTracker()` gives access to the frontend. | `include/x/haste/event_patch_tracker.h`, `include/x/haste/haste_event_patch_tracker.h` |
| 14 | **Plain-CMake library build**: no ROS, installs and exports `x::x`. Includes a ROS-free dataset driver and examples. | `CMakeLists.txt`, `cmake/xConfig.cmake.in`, `examples/` |

Outlier removal (`haste_enable_outlier_removal: true`) and `haste_bootstrap_from_frames: false` are set in
`tools/haste_event_detection/overrides_event_detection.yaml`. Fix A and the timeout only act when
`haste_bootstrap_from_frames` is false.

Bug fix in the fork's own frame-free mode (row 2): without any frame, `getCurrentImage()` returned a `TiledImage` with
uninitialized tile sizes, and `TrackManager::manageTracks` → `TiledImage::setTileForFeature`
(`src/x/vision/tiled_image.cpp`, lines 179–185) could loop forever. The blank image now gets the tiling from `Params`.
This only hit runs that feed no images at all; the rosbag and text-driver results are unchanged.

The multi-track tracker interface (one object holding all tracks), a build option without the original HASTE, and
the option to wrap an unmodified upstream HASTE are on branch `claude/multi-track-haste`.

Bug fix in stock code: `AsyncFeatureInterpolator::getMatchListFromPatches` wrote to the events performance logger
without a null check. It crashed whenever the VIO was constructed without loggers, which is the normal case when x is
used as a library (`src/x/eklt/async_feature_interpolator.cpp`).

### New parameters (all optional; missing keys keep the stock defaults)

| key | default (struct) | used for tests | meaning |
|-----|------------------|----------------|---------|
| `haste_event_detection` | `false` | `true` | frame-free mode with event-based detection |
| `haste_detector_type` | `efast` | `efast` | detector selected in `makeEventFeatureDetector()` |
| `haste_det_window_s` | 0.05 | 0.05 | detection window length; seeds get the timestamp of its last event |
| `haste_det_min_interval_s` | 0.05 | 0.05 | minimum time between detections |
| `haste_det_min_events` | 1000 | 1000 | minimum number of events in the window |
| `haste_det_min_running` | -1 (off) | -1 | optional extra trigger |
| `haste_init_timeout_s` | -1 (off) | 0.5 | discard seeds not initialized by HASTE within this time |
| `haste_fix_init_track` | `false` | `false` (and `true` as ablation) | Fix A |
| `haste_efast_window_s` | 0.01 | 0.01 | stand-in only: use eFAST corner events of the last 10 ms of the window |
| `haste_efast_min_score` | 3 | 3 | stand-in only: minimum number of corner events in a 3×3 neighbourhood |

`haste_detection_min_distance` (stock) sets the minimum seed distance to active features and between seeds. The
image border is the HASTE patch half size, as for frame-based detection in `AsyncFeatureTracker::extractFeatures`.

### Plugging in your own detector

```cpp
class MyDetector : public x::EventFeatureDetector {
  std::vector<x::DetectedFeature> detect(const std::deque<x::Event>& window, double t_end,
                                         const std::vector<cv::Point2d>& active, int max_n,
                                         int min_distance, int border) override {
    // window: last haste_det_window_s seconds, oldest first; t_end == window.back().ts
    // return up to max_n {pt, t = t_end, score}; keep min_distance to `active` and to each other
  }
};
// either add it to makeEventFeatureDetector() (src/x/haste/event_feature_detector.cpp) and select it with
// haste_detector_type, or inject it after setUp(): haste_tracker.setEventFeatureDetector(std::make_unique<MyDetector>());
```

Event coordinates are raw (distorted) pixels, as delivered by the camera. The seed timestamp `t` is where HASTE starts
collecting template events. Use `t_end` for "seed = last event of the detection window".

### Stand-in detector (eFAST)

`EfastDetector` runs the eFAST corner test (Mueggler et al. 2017, Sec. 2, pp. 4–5) on every event:
- one Surface of Active Events per polarity (Eq. (2), p. 4);
- an arc of 3–6 pixels on the radius-3 circle and an arc of 4–8 pixels on the radius-4 circle, each more recent than
  the rest of its circle (p. 5, Fig. 3).

The arc test is ported from the authors' reference code (`uzh-rpg/rpg_corner_events`, commit `e6c8862`,
`fast_detector.cpp`). Turning corner events into seeds is our own choice and is not part of eFAST:
1. take corner events of the last `haste_efast_window_s` = 10 ms;
2. score each pixel by the number of corner events in its 3×3 neighbourhood;
3. select greedily by score with a minimum score, minimum distance and image border;
4. set the seed timestamp to the end of the 50 ms window.

## Results (first pass)

**Stock behaviour check:** with stock parameters, the fork and upstream `fe2facf` produce bit-identical `pose.csv` and
`event_tracks.csv` on *Shapes 6DOF* (HASTE frontend), and identical `pose.csv` for frame-based xVIO.

Protocol as in x_evaluate / EKLT-VIO (Mahlknecht et al. 2022, Table II):
- 4-DoF (position + yaw) alignment on ground-truth time [3 s, 8 s];
- **MPE** = mean position error / ground-truth length, in %;
- reimplemented in `tools/haste_event_detection/eval_traj.py`.

Single runs on a 4-core x86 container; runs are deterministic.

**Harness check against Mahlknecht et al. 2022, Table II:**

| | KLT-VIO / xVIO frames | HASTE-VIO stock |
|-|-|-|
| Boxes 6DOF, paper | 0.97 | 2.03 |
| Boxes 6DOF, this setup | 0.97 | 2.14 |
| Shapes 6DOF, paper | 1.80 | 2.35 |
| Shapes 6DOF, this setup | 1.82 | 1.10 |

**MPE [%]:**

| Sequence | xVIO (frames) | HASTE, frame seeds (stock) | frame seeds + Fix A | **event seeds (eFAST, 50 ms window)** | event seeds + Fix A |
|---|---|---|---|---|---|
| ECD Shapes 6DOF (60 s) | 1.82 | 1.10 | 0.83 | **1.03** | 1.26 |
| ECD Boxes 6DOF (60 s) | 0.97 | 2.14 | 3.08 | **0.57** | 0.80 |
| UZH-FPV outdoor_forward_1, from motion onset (41 s, 230 m) | 1.32 | diverges (576) | diverges (524) | not run | diverges (658) |

**Feature initialization:**
- From `haste_feature_events.csv`.
- For frame seeds, the latency is measured from the frame timestamp.
- For event seeds, it is measured from the seed timestamp, which is the end of the 50 ms window.
- For event seeds, "found / requested" means seeds found ÷ free slots offered to the detector.

| Run | seeds found / requested | HASTE inits | median (p90) seed→init [ms] | init timeouts | median track life after init [ms] |
|---|---|---|---|---|---|
| Shapes, frame seeds | – | 6747 | 11.6 (25.9) | – | 86 |
| Shapes, event seeds | 9312 / 36964 | 9295 | 2.1 (5.5) | 14 | 86 |
| Boxes, frame seeds | – | 10140 | 6.0 (19.7) | – | 45 |
| Boxes, event seeds | 32457 / 40416 | 32457 | 1.0 (2.9) | 0 | 30 |
| FPV outdoor, frame seeds | – | 4157 | 9.6 (42.1) | – | 71 |
| FPV outdoor, event seeds (+Fix A) | 1408 / 12637 | 1407 | 6.9 (23.9) | 1 | 206 |

eFAST detection takes about 0.2–0.3 ms per call. Whole runs with event seeds took about 1.5× (Shapes) and 2× (Boxes)
the wall time of frame-seeded runs. These were parallel runs, so the timing is rough. The likely causes are the
per-event eFAST/SAE update and the roughly 3× more HASTE initializations, which were not profiled.

**Fix A** does not help here: it is worse in 3 of 4 comparisons. One plausible reason is that the x_evaluate HASTE
params use `nearest-neighbor` feature interpolation, so the stationary seed segment does little harm, while resetting
the track delays a feature's first measurement. It therefore stays off by default and in
`overrides_event_detection.yaml`. Revisit it with linear interpolation or a centred initialization.

**Reading the numbers.** These are single runs per sequence without parameter tuning for event seeding. Single
parameter changes such as Fix A move the MPE by up to ±1 percentage point, so differences of that size do not show that
one variant is better. What the runs do show:
1. the frame-free pipeline runs end to end;
2. HASTE initializes event-detected seeds within a few ms of the end of the detection window (with future-only
   initialization nearly all seeds initialize);
3. on ECD, trajectory accuracy with event seeds is at least as good as with frame seeds (Boxes 0.57 % vs 2.14 %).

On UZH-FPV *outdoor_forward_1*, frame-based xVIO works but **every HASTE-VIO configuration diverges, stock frame-seeded
HASTE-VIO included**. This is a limitation of HASTE-VIO with the x_evaluate FPV parameters on this sequence, not of the
event detection. A few stock-parameter variations were tried (outlier threshold, EKF update rate/strategy, outlier
removal off) and none helped. The eFAST stand-in also finds few seeds there: about 10 % of the requested features at
~150 kEv/s. Your own detector may behave differently.

### Reproducing

```bash
# 1) build container (Ubuntu 20.04 / ROS Noetic). easy_profiler v2.1.0 and Eigen 3.4.0 sources next to the Dockerfile:
cd tools/build && git clone -b v2.1.0 https://github.com/yse/easy_profiler && \
  git clone -b 3.4.0 https://gitlab.com/libeigen/eigen.git && docker build -t xevents-noetic . && cd -
# 2) workspace: ROOT/ws/src/{x -> x_events, x_evaluate, dvs_msgs (rpg_dvs_ros), shims (tools/build/catkin_shims/*)}
ROOT=/abs/root tools/build/run.sh "catkin init && catkin config --extend /opt/ros/noetic -DCMAKE_BUILD_TYPE=Release && catkin build x x_evaluate"
# 3) data in ROOT/data/rpg_davis_data/{shapes,boxes}_6dof.bag, ROOT/data/fpv/outdoor_forward_1_davis_with_gt.bag
T=$ROOT/x_events/tools/haste_event_detection
ROOT=/abs/root tools/build/run.sh "$T/run_sequence.sh shapes_6dof $ROOT/results/shapes_evdet $T/overrides_event_detection.yaml"
python3 $T/eval_traj.py $ROOT/results/shapes_evdet
# FRONTEND=XVIO for frame-based xVIO; extra key=value arguments override single parameters
```

ROS-free (plain CMake, see "Using x as a library" below). Data in the ECD text format, e.g. `shapes_6dof.zip` unpacked
to `ROOT/data/ecd_txt/shapes_6dof`. The ECD text timestamps are relative; `--time_offset 1468939993.067416` maps them
to the rosbag epoch, so the `params_in.yaml` written by `run_sequence.sh` (initial state at the bag epoch) can be reused.
Run the following inside the build container (it has Eigen 3.4, easy_profiler, glog, Ceres and yaml-cpp):
```bash
cmake -S x_events -B build-lib -DX_USE_CATKIN=OFF -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=$ROOT/install-x
cmake --build build-lib -j && cmake --install build-lib
cmake -S x_events/examples -B build-ext -DCMAKE_PREFIX_PATH=$ROOT/install-x && cmake --build build-ext -j
build-ext/run_dataset --data $ROOT/data/ecd_txt/shapes_6dof --time_offset 1468939993.067416 \
  --params $ROOT/results/shapes_evdet/params_in.yaml --event_logs --output $ROOT/results/lib_shapes_evdet
python3 $T/eval_traj.py $ROOT/results/lib_shapes_evdet
```

Build notes:
- HASTE needs Eigen ≥ 3.4. Noetic ships 3.3.7, and ROS' `FindEigen3` always picks `/usr/include/eigen3`, so the
  container replaces those headers.
- The JPL `*_catkin` wrapper packages are replaced by the thin shims in `tools/build/catkin_shims`.
- The Ceres shim links `libceres` directly to bypass `CeresConfig.cmake`'s Eigen version check. Ceres is only used by
  the EKLT optimizer, not by HASTE.
- `tools/haste_event_detection/fpv_outdoor_forward_overrides.yaml` converts the UZH-FPV outdoor-forward DAVIS
  calibration and documents the initial state, including a caveat on the ground-truth attitude.

## Using x as a library (no ROS)

The `x` library has no ROS code dependency. ROS was only used for the catkin build and for the rosbag-reading drivers
(`x_evaluate/test/evaluate.cpp`, `x_vio_ros`). The top-level `CMakeLists.txt` now has two modes:

| mode | when | result |
|---|---|---|
| catkin (upstream behaviour) | invoked by catkin_tools / catkin_make (they pass `CATKIN_DEVEL_PREFIX`), or `-DX_USE_CATKIN=ON` | unchanged catkin package `x` |
| plain CMake | otherwise (`-DX_USE_CATKIN=OFF`) | library target `x::x` with usage requirements, `install()` and `find_package(x)` support, examples |

Plain-mode dependencies:
- OpenCV and easy_profiler.
- Eigen ≥ 3.4, needed by the vendored HASTE.
- glog, found by CMake config or pkg-config.
- Ceres, whose headers are included through `x/eklt/types.h`. The library itself is only used by the EKLT optimizer.
  If `CeresConfig.cmake` rejects Eigen 3.4, Ceres is located without it.

```bash
cmake -S x_events -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=$PWD/install
cmake --build build -j && cmake --install build
```

```cmake
# in your project
find_package(x REQUIRED)                  # -DCMAKE_PREFIX_PATH=<install prefix>
target_link_libraries(my_app PRIVATE x::x)
# or: add_subdirectory(x_events) with X_USE_CATKIN=OFF, then link x::x
```

```cpp
// API, as in examples/run_dataset.cpp (parameters from the same yaml files as x_evaluate)
x::Params params;  x::ParameterLoader().loadXParams(params, yaml_getter);
x::HASTEVIO vio;                                   // or x::VIO (frames), x::EKLTVIO
vio.setUp(params);
vio.getHasteTracker().setEventFeatureDetector(...);   // optional, see "Plugging in your own detector"
vio.getHasteTracker().setPatchTrackerFactory(...);    // optional, see "Replacing the HASTE tracker"
vio.initAtTime(t0);
x::State s = vio.processImu(t, seq, w_m, a_m);           // in time order, interleaved with:
s = vio.processEventsMeasurement(event_array, tracker_img, feature_img);
s = vio.processImageMeasurement(t, seq, image, feature_img);   // optional with haste_event_detection
```

**Examples** (`examples/`, built in plain mode or standalone against an installed `x`):
- **`run_dataset`**: a ROS-free driver for datasets in the Event-Camera-Dataset text format (`events.txt`, `imu.txt`,
  `images.txt`, `groundtruth.txt`). It writes `pose.csv`/`gt.csv` in the x_evaluate format, so
  `tools/haste_event_detection/eval_traj.py` works on them. Options: `--frontend HASTE|XVIO|EKLT`,
  `--patch_tracker haste|haste-factory|centroid`, `--event_logs`, `--time_offset`, `--event_packet_s`,
  `--from`/`--to`.
- **`haste_api_smoke_test`**: a synthetic moving square, for a quick API check.
- **`centroid_patch_tracker.h`**: a deliberately simple custom tracker that shows the `EventPatchTracker` contract.

**Validation**, on *Shapes 6DOF* (ECD `shapes_6dof.zip`, same parameters as the rosbag runs above):

| run | MPE [%] | note |
|---|---|---|
| xVIO, text driver | 1.31 | rosbag run: 1.82 |
| HASTE stock, text driver | 1.21 | rosbag run: 1.10 |
| HASTE via `--patch_tracker haste-factory` | 1.21 | **bit-identical** to the default tracker, so the factory path changes nothing |
| HASTE + eFAST event seeds, text driver | 1.16 | rosbag run: 1.03; 9260 seeds, median seed→init 2.1 ms |
| HASTE + event seeds + `centroid` example tracker | 277 (diverges) | the toy tracker exercises the plumbing but is not a usable tracker |

Text files and bag contain the same data: same message counts, timestamps equal to 2.4·10⁻⁷ s. The differences come
from processing order:
- the rosbag driver processes messages in recording order, and the bag recorded images ≈32 ms, IMU ≈10 ms and event
  packets ≈7 ms after their timestamps;
- `run_dataset` processes in timestamp order.

The plain build uses the same compiler flags as the catkin build. After all changes, the catkin build still reproduces
upstream bit-identically.

## Replacing the HASTE tracker

`HasteTracker` manages the patches: seeding, discarding, the EKF interpolation and the logs. Each patch owns one
`x::EventPatchTracker` (`include/x/haste/event_patch_tracker.h`):

```cpp
class MyTracker : public x::EventPatchTracker {
 public:
  MyTracker(double t, double x, double y, double theta);          // seed
  Update pushEvent(const x::Event &e) override;  // kOutOfRange | kInitializing | kRegular | kState
  double t() const override; double x() const override; double y() const override;
  double theta() const override;
};

vio.setUp(params);
vio.getHasteTracker().setPatchTrackerFactory(
    [](double t, double x, double y, double theta, const x::Params &p) -> x::EventPatchTrackerPtr {
      return std::make_shared<MyTracker>(t, x, y, theta);
    });
```

The contract is in the header. In short:
- Events arrive in time order, only those with `ts` ≥ the patch's current time, and in distorted pixel coordinates.
  `Event` also carries the polarity.
- Return `kState` when `t()`, `x()`, `y()` change. The first `kState` marks the tracker as initialized; this feeds
  `haste_running_`, the timeout, Fix A and the logs.
- Return `kRegular` when an event was used but the state is unchanged.
- `x::makeHastePatchTracker` is the default factory. You can wrap it, e.g. to run your tracker next to HASTE.

Things to know when bringing **your own copy of HASTE**:
- The vendored HASTE headers (`include/x/haste/tracking`, `core`) define non-inline functions, so `libx` includes them
  in exactly one translation unit (`src/x/haste/haste_tracker.cpp`).
- A second copy with the same namespace and class names (`haste::HypothesisPatchTracker`, …) in your code will cause
  duplicate or ODR-violating symbols when linked with `libx`. Either put your version in its own namespace (e.g.
  `myhaste::`) and wrap it in an `EventPatchTracker`, or replace the vendored sources in `include/x/haste/` in place.
  The latter needs no interface code, as long as the class keeps the `pushEvent`/`t`/`x`/`y`/`theta` API that
  `HasteEventPatchTracker` uses.
- `haste_bootstrap_from_frames: true` (KLT template bootstrapping) uses HASTE internals and only works with the
  default tracker; it throws otherwise.
- `haste_patch_size` (31) is only used by HasteTracker for the detection border. Your tracker decides its own patch
  size. If it differs, set `haste_patch_size` accordingly.

## References

- F. Mahlknecht, D. Gehrig, J. Nash, F. M. Rockenbauer, B. Morrell, J. Delaune, D. Scaramuzza, "Exploring Event Camera-based Odometry for Planetary Robots", *IEEE RA-L* 7(4):8651–8658, 2022, doi:10.1109/LRA.2022.3187826 (arXiv:2204.05880). HASTE-VIO/EKLT-VIO/KLT-VIO on the Event-Camera Dataset: Table II.
- I. Alzugaray, M. Chli, "HASTE: multi-Hypothesis Asynchronous Speeded-up Tracking of Events", *BMVC* 2020. Code: github.com/ialzugaray/haste (MIT licence), a JPL-modified copy vendored in `include/x/haste/`. Template/initialization constants are cited from the code: vendored `kEventWindowSize` = 97, `kPatchSize` = 31 (`include/x/haste/tracking/hypothesis_tracker.hpp`, lines 38–43); upstream (commit 955c80a) `kEventWindowSize` = 193 (`include/haste/tracking/hypothesis_tracker.hpp`, line 38: `kTextureFactor` = 0.2). Page numbers in the paper were not checked.
- E. Mueggler, C. Bartolozzi, D. Scaramuzza, "Fast Event-based Corner Detection", *BMVC* 2017. SAE: Sec. 2, Eq. (2), p. 4. Corner test: Sec. 2, p. 5, Fig. 3. Code: github.com/uzh-rpg/rpg_corner_events.
- E. Mueggler, H. Rebecq, G. Gallego, T. Delbruck, D. Scaramuzza, "The Event-Camera Dataset and Simulator", *IJRR* 36(2):142–149, 2017 (Shapes/Boxes 6DOF).
- J. Delmerico, T. Cieslewski, H. Rebecq, M. Faessler, D. Scaramuzza, "Are We Ready for Autonomous Drone Racing? The UZH-FPV Drone Racing Dataset", *ICRA* 2019 (outdoor_forward_1, DAVIS346).
- Z. Zhang, D. Scaramuzza, "A Tutorial on Quantitative Trajectory Evaluation for Visual(-Inertial) Odometry", *IROS* 2018 (4-DoF alignment for VIO).

---

# The X Library

Generic C++ library for vision-based navigation, with multi-sensor fusion capabilities for thermal, range, solar and GPS measurements.

See the [xWiki](https://github.com/jpl-x/x/wiki) for more information about [x](https://github.com/jpl-x/x/wiki/the-x-Library).
