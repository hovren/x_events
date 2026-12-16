# Fork: event-based feature detection for HASTE-VIO

This fork of [jpl-x/x_events](https://github.com/jpl-x/x_events) (branch `events`, base commit `fe2facf`) can be
built and used as a plain CMake library without ROS (see [below](#using-x-as-a-library-no-ros)), lets you replace
the HASTE tracker with your own (one **multi-track** object holding all tracks, or one object per seed; see
[below](#replacing-the-haste-tracker)), can be built **without the original HASTE** at all, and lets the
HASTE-VIO frontend run **without APS frames**. New features come from an **event-based detector that works on a time
window of past events** (default 50 ms), and HASTE builds each template itself from the events *after* the seed
(non-centred, future-only initialization). An [eFAST](#references) corner detector serves as a stand-in for your own
detector. All stock behaviour is unchanged unless the new parameters are set.

Integration notes for plugging in your own detector and tracker (architecture, contracts, pitfalls, commands,
baselines, verification checklist): [`INTEGRATION.md`](INTEGRATION.md).
Design notes of the multi-track tracker interface (implemented on branch `claude/multi-track-haste`):
[`MULTI_TRACK_TRACKER.md`](MULTI_TRACK_TRACKER.md).

## Changes

| # | Change | Where |
|---|--------|-------|
| 1 | **Per-event hook** `virtual void onEvent(const Event&)` in `AsyncFeatureTracker`, called at the top of the per-event loop in `processEvents()` before the patches are updated. | `include/x/eklt/async_feature_tracker.h`, `src/x/eklt/async_feature_tracker.cpp` |
| 2 | **Frame-free mode** `setFrameFree()`: drops the "no image yet" gate in `processEvents()`, skips the image-buffer stepping (`updateFirstImageBeforeTime`, `onNewImageReceived`), never calls `onInit()`, keeps only the latest frame for visualization, and returns a blank image from `getCurrentImage()` if no frame was received. Enabled by `haste_event_detection: true`. | same |
| 3 | **Slot pool on the first event**: `haste_max_corners` patches are created, all marked lost. The pool is never resized, because `discardPatch()` stores indices derived from addresses. | `HasteTracker::onEvent`, `src/x/haste/haste_tracker.cpp` |
| 4 | **Detection window buffer**: a `std::deque<Event>` of the last `haste_det_window_s` seconds (default 0.05). | `HasteTracker::onEvent` |
| 5 | **Refill trigger** in `onPostEvent()`. Uses the stock rule `#lost > haste_max_corners - haste_min_corners` (as in `HasteTracker::onNewImageReceived`), and additionally requires a full window, a rate limit (`haste_det_min_interval_s`) and a minimum event count (`haste_det_min_events`). | `HasteTracker::onPostEvent`, `needsNewFeatures` |
| 6 | **New features**: for each detection `f`, a lost slot gets `patch.reset(f.pt, f.t)` and a new track starting at `(f.t, f.pt)` (`HasteTracker::startTrack` → `EventTrackManager::addTrack`). HASTE then initializes from the next `kEventWindowSize` = 97 in-patch events with `ts >= f.t`. The constant is 1 + 2·⌊`kTextureFactor`·31²/2⌋ with `kTextureFactor` = 0.1 in the vendored copy (`x/haste/tracking/hypothesis_tracker.hpp`, lines 38–43; guarded by a `static_assert` in `src/x/haste/haste_track_manager.cpp`). See also `HypothesisPatchTracker::pushEvent`/`initializeTracker` in `x/haste/tracking/hypothesis_tracker_impl.hpp`. **Correction:** an earlier version of this README said 193 and attributed it to a commented-out `types.hpp`. In fact 193 is the window of *upstream* HASTE, which uses `kTextureFactor` = 0.2 in its live code (github.com/ialzugaray/haste, commit 955c80a, `include/haste/tracking/hypothesis_tracker.hpp`, line 38). The vendored copy changed it to 0.1 (see row 16). | `HasteTracker::detectAndSeedFeatures` |
| 7 | **"Fix A"** (`haste_fix_init_track`): `HastePatch::haste_running_` marks whether HASTE has produced a state. On the first `kStateEvent` the track is *reset* to the HASTE state instead of appended to. Without this, `(t_seed, seed) → (t_init, seed)` forms a stationary segment, and the interpolator (`AsyncFeatureInterpolator`, needs ≥ 2 track points) turns it into a zero-flow measurement. Applies to frame-based seeding too. | `include/x/haste/haste_patch.h`, `HasteTracker::applyUpdate` |
| 8 | **Initialization timeout** (`haste_init_timeout_s`): a seed that HASTE has not initialized within this time is discarded and its slot freed. | `HasteTracker::updatePatches` |
| 9 | **Logging**: `haste_detections.csv` (one row per detection) and `haste_feature_events.csv` (`seed` / `init` with seed→init latency / `timeout` / `lost` with track lifetime) in the output folder, plus a one-line summary on exit. | `include/x/eklt/types.h` (`EventsPerformanceLogger`) |
| 10 | **Optional trigger on running patches** (`haste_det_min_running`): also detect if fewer patches than this have a running HASTE state. | `HasteTracker::needsNewFeatures` |
| 11 | **Pluggable detector interface** `EventFeatureDetector` plus factory, and the **eFAST stand-in** `EfastDetector`. | `include/x/haste/event_feature_detector.h`, `include/x/haste/efast_detector.h`, `src/x/haste/{event_feature_detector,efast_detector}.cpp` |
| 12 | Evaluation and build tooling. | `tools/haste_event_detection/`, `tools/build/` |
| 13 | **Per-seed tracker interface** `EventPatchTracker`, installed with `HasteTracker::setPatchTrackerFactory()` (wrapped in a `PerPatchTrackManager`, row 15). `HASTEVIO::getHasteTracker()` gives access to the frontend. | `include/x/haste/event_patch_tracker.h`, `include/x/haste/per_patch_track_manager.h` |
| 14 | **Plain-CMake library build**: no ROS, installs and exports `x::x`. Includes a ROS-free dataset driver and examples. | `CMakeLists.txt`, `cmake/xConfig.cmake.in`, `examples/` |
| 15 | **Multi-track tracker interface** `EventTrackManager`: one object holds all tracks and gets every event once (`addTrack` / `removeTrack` / `pushEvent` → list of `TrackUpdate`). `HasteTracker` always works through it. A new virtual `AsyncFeatureTracker::updatePatches(event)` replaces the per-patch loop; its default is the upstream loop, so EKLT is unchanged. `HasteTracker::updatePatches` applies init timeouts and updates in slot order, so outputs stay bit-identical. `HastePatch` no longer owns a tracker object. Install your own with `HasteTracker::setTrackManager()`. | `include/x/haste/event_track_manager.h`, `include/x/eklt/async_feature_tracker.h`, `HasteTracker::{updatePatches,applyUpdate,startTrack,stopTrack}` |
| 16 | **Original HASTE behind a thin wrapper**, without changes to the HASTE code: `x::makeHasteTrackManager` (the default) and `x::makeHastePatchTracker` (one HASTE tracker per seed). This is the only translation unit that includes HASTE headers, and it is only compiled with `-DX_WITH_ORIGINAL_HASTE=ON` (the default). With OFF, libx contains no HASTE code and installs no HASTE headers. `-DX_ORIGINAL_HASTE_SOURCE=upstream -DX_HASTE_UPSTREAM_DIR=<checkout>` wraps an unmodified upstream HASTE instead of the vendored copy. The vendored copy is a JPL-modified HASTE: `Scalar = double` (upstream: `float`), `kTextureFactor` 0.1 (0.2), an added `initializeTrackerWithTemplate` for KLT bootstrapping, an added call in `HasteDifferenceStarTracker::updateHypothesesScore` whose result is discarded (`eventWindowToModel` is `const`, so it only costs time), and otherwise only include paths and commented-out code. | `src/x/haste/haste_track_manager.cpp`, `include/x/haste/haste_track_manager.h`, `CMakeLists.txt` |
| 17 | **Bug fix** (from row 2): without any frame, `getCurrentImage()` returned a `TiledImage` with uninitialized tile sizes, and `TrackManager::manageTracks` → `TiledImage::setTileForFeature` (`src/x/vision/tiled_image.cpp`, lines 179–185) could loop forever. The blank image now gets the tiling from `Params` (`n_tiles_h`, `n_tiles_w`, `max_feat_per_tile`). This only hit runs that feed no images at all. | `AsyncFeatureTracker::setFrameFree`, `getCurrentImage` |

Outlier removal (`haste_enable_outlier_removal: true`) and `haste_bootstrap_from_frames: false` are set in
`tools/haste_event_detection/overrides_event_detection.yaml`. Fix A and the timeout only act when
`haste_bootstrap_from_frames` is false.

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

Build options (fork extension):

| option | default | meaning |
|---|---|---|
| `X_USE_CATKIN` | ON if invoked by catkin | catkin package or plain CMake library |
| `X_BUILD_EXAMPLES` | ON | plain mode: build `examples/` |
| `X_WITH_ORIGINAL_HASTE` | ON | compile the wrapper around the original HASTE (`src/x/haste/haste_track_manager.cpp`). OFF: no HASTE code in libx, a tracker must be injected |
| `X_ORIGINAL_HASTE_SOURCE` | `vendored` | `vendored` (`include/x/haste/{core,tracking,types}`) or `upstream` |
| `X_HASTE_UPSTREAM_DIR` | – | checkout of github.com/ialzugaray/haste, for `upstream` |

`x::x` exports the compile definition `X_WITH_ORIGINAL_HASTE` (1 or 0), so your code can test it with `#if`.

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
vio.getHasteTracker().setTrackManager(...);           // optional, see "Replacing the HASTE tracker"
                                                      // (or setPatchTrackerFactory(...) for per-seed trackers)
vio.initAtTime(t0);
x::State s = vio.processImu(t, seq, w_m, a_m);           // in time order, interleaved with:
s = vio.processEventsMeasurement(event_array, tracker_img, feature_img);
s = vio.processImageMeasurement(t, seq, image, feature_img);   // optional with haste_event_detection
```

**Examples** (`examples/`, built in plain mode or standalone against an installed `x`):
- **`run_dataset`**: a ROS-free driver for datasets in the Event-Camera-Dataset text format (`events.txt`, `imu.txt`,
  `images.txt`, `groundtruth.txt`). It writes `pose.csv`/`gt.csv` in the x_evaluate format, so
  `tools/haste_event_detection/eval_traj.py` works on them. Options:
  - `--frontend HASTE|XVIO|EKLT`;
  - `--tracker haste|haste-per-patch|centroid|grid-centroid` (`--patch_tracker` is an alias, `haste-factory` an
    alias of `haste-per-patch`);
  - `--event_logs`, `--time_offset`, `--event_packet_s`, `--from`/`--to`.
- **`haste_api_smoke_test params.yaml [haste|centroid|grid-centroid]`**: a synthetic moving square, for a quick API
  check. It feeds no images, so it also covers the frame-free blank-image path.
- **`centroid_patch_tracker.h`**: a deliberately simple per-seed tracker that shows the `EventPatchTracker`
  contract.
- **`grid_centroid_track_manager.h`**: the same toy rule as a multi-track `EventTrackManager` with a spatial grid,
  as a template for your own multi-track tracker.

**Validation**, on *Shapes 6DOF* (ECD `shapes_6dof.zip`, same parameters as the rosbag runs above):

| run | MPE [%] | note |
|---|---|---|
| xVIO, text driver | 1.31 | rosbag run: 1.82 |
| HASTE stock, text driver | 1.21 | rosbag run: 1.10 |
| HASTE via `--tracker haste-per-patch` | 1.21 | **bit-identical** to the default tracker |
| HASTE + eFAST event seeds, text driver | 1.16 | rosbag run: 1.03; 9260 seeds, median seed→init 2.1 ms |
| HASTE + event seeds + `centroid` / `grid-centroid` example trackers | 277 (diverges) | the toy trackers exercise the plumbing but are not usable trackers |
| upstream HASTE (`X_ORIGINAL_HASTE_SOURCE=upstream`), frame seeds / event seeds | 1.44 / 1.55 | see "Replacing the HASTE tracker" |

Text files and bag contain the same data: same message counts, timestamps equal to 2.4·10⁻⁷ s. The differences come
from processing order:
- the rosbag driver processes messages in recording order, and the bag recorded images ≈32 ms, IMU ≈10 ms and event
  packets ≈7 ms after their timestamps;
- `run_dataset` processes in timestamp order.

The plain build uses the same compiler flags as the catkin build. After all changes, the catkin build still reproduces
upstream bit-identically.

## Replacing the HASTE tracker

`HasteTracker` manages the patches: seeding, discarding, the EKF interpolation and the logs. The tracking itself is
done by **one** `x::EventTrackManager` (`include/x/haste/event_track_manager.h`), which holds all active tracks and
receives every event once:

```cpp
class MyTracker : public x::EventTrackManager {          // e.g. your multi-track HASTE
 public:
  void addTrack(int id, double t, double x, double y, double theta) override;   // seed (distorted px)
  void removeTrack(int id) override;                                            // idempotent
  void pushEvent(const x::Event &e, std::vector<x::TrackUpdate> &updates) override;
  // append {id, kState | kRegular | kLost, t, x, y, theta} for the tracks this event updated
};

vio.setUp(params);
vio.getHasteTracker().setTrackManager(std::make_shared<MyTracker>(/*...*/));   // before the first event
```

There are three ways to provide the tracker:

| tracker | how | notes |
|---|---|---|
| original HASTE (default) | nothing; `x::makeHasteTrackManager(params)` | one HASTE tracker per track inside one manager. Needs `X_WITH_ORIGINAL_HASTE=ON` |
| your multi-track tracker | `setTrackManager(ptr)` | e.g. a grid to find the tracks an event can belong to; see `examples/grid_centroid_track_manager.h` |
| one object per seed | `setPatchTrackerFactory(factory)` with an `x::EventPatchTracker` | wrapped in `x::PerPatchTrackManager`; every event goes to every tracker. `x::makeHastePatchTracker` is one original HASTE tracker |

The contract is in the header. In short:
- **Ids:** they are the patch ids (`AsyncPatch::getId()`), unique and never reused.
- **Coordinates:** distorted pixel coordinates.
- **Events:** time ordered, each passed to `pushEvent` exactly once.
- **Reference time:** a track must ignore events older than its reference time. That is the seed time, then the `t`
  of its last reported update. This reproduces the stock guard `patch.getCurrentTime() > event.ts`, which matters
  when events arrive behind already processed images.
- **Initialization:** the first `kState` of a track marks it as initialized, which feeds the init timeout, Fix A and
  the seed→init statistics.
- **Discarding:** `removeTrack` is called for every discard: out of view, EKF outlier, init timeout or `kLost`.
- **Bootstrapping:** KLT bootstrapping from frames (`haste_bootstrap_from_frames: true`) needs
  `supportsFrameBootstrap()` and `bootstrapTrack()`. Only the vendored HASTE provides them.

`HasteTracker::updatePatches` applies the init timeouts and the reported updates **in slot order**, as the
upstream per-patch loop did. Discarded slots therefore enter `lost_indices_` in the same order, which decides where
the next seeds go and thereby the order of the EKF matches. The order of the updates from `pushEvent` does not
matter.

**Building without the original HASTE.** Configure with `-DX_WITH_ORIGINAL_HASTE=OFF`. Then libx:
- contains no HASTE code (no `haste::` symbols);
- does not install `x/haste/{core,tracking,types}`, `x/haste/types.h` or `x/haste/haste_track_manager.h`;
- defines `X_WITH_ORIGINAL_HASTE=0` for consumers of `x::x`.

A tracker must then be installed with `setTrackManager` or `setPatchTrackerFactory`; otherwise the first seed
throws with an explanation. This is the setup for your own HASTE version in the `haste::` namespace: nothing in libx
collides with it.

**Wrapping an unmodified upstream HASTE.** Configure with `-DX_ORIGINAL_HASTE_SOURCE=upstream
-DX_HASTE_UPSTREAM_DIR=<checkout of github.com/ialzugaray/haste>` (tested with commit 955c80a). The same thin wrapper
is then compiled against the upstream headers, which only that one source file sees. Upstream HASTE has
`Scalar = float`, so the wrapper rebases timestamps to the first seed or event. Upstream's own note,
`include/haste/tracking/hypothesis_tracker.hpp` lines 21–26, asks for exactly this. Upstream has no frame
bootstrapping. On *Shapes 6DOF* (text driver) upstream HASTE gives:
- frame seeds: MPE 1.44 % (vendored: 1.21 %);
- eFAST event seeds: MPE 1.55 % (vendored: 1.16 %), median seed→init latency 4.2 ms (vendored: 2.1 ms), as expected
  from its 193-event template window.

**Verification of the multi-track path**, *Shapes 6DOF*. "Bit-identical" means `pose.csv` compared with `cmp`
against the outputs of the per-patch implementation (`claude/event-detector-haste` at 843c232):

| run | result |
|---|---|
| default (multi-track wrapper), frame seeds, text driver | bit-identical to the per-patch implementation (MPE 1.21 %). This includes events that arrive behind the first image, which exercise the reference-time guard |
| default, eFAST event seeds, text driver | bit-identical, including `event_tracks.csv` and `haste_feature_events.csv` (MPE 1.16 %) |
| `--tracker haste-per-patch` (HASTE per seed through `PerPatchTrackManager`) | bit-identical to the above, for both seeding modes |
| frame seeds + `haste_bootstrap_from_frames: true` | bit-identical (KLT template bootstrapping through `bootstrapTrack`) |
| `--tracker grid-centroid` (toy multi-track tracker with a spatial grid) vs `--tracker centroid` (the same toy rule per seed) | bit-identical. Against the old run, identical when the examples are compiled with the same flags (the toy tracker's arithmetic is in the example code) |
| build with `X_WITH_ORIGINAL_HASTE=OFF`, `--tracker grid-centroid` | bit-identical to the same run with HASTE built in |
| catkin build, rosbag driver (`evaluate`): Shapes frame seeds, Shapes event seeds, Boxes event seeds | `pose.csv` and `event_tracks.csv` bit-identical to the per-patch implementation (MPE 1.10 / 1.03 / 0.57 %) |
| synthetic smoke test without images (`haste_api_smoke_test`, all three trackers, with and without the original HASTE) | exits normally. It hung before the blank-image fix (changes table, row 17) |

## References

- F. Mahlknecht, D. Gehrig, J. Nash, F. M. Rockenbauer, B. Morrell, J. Delaune, D. Scaramuzza, "Exploring Event Camera-based Odometry for Planetary Robots", *IEEE RA-L* 7(4):8651–8658, 2022, doi:10.1109/LRA.2022.3187826 (arXiv:2204.05880). HASTE-VIO/EKLT-VIO/KLT-VIO on the Event-Camera Dataset: Table II.
- I. Alzugaray, M. Chli, "HASTE: multi-Hypothesis Asynchronous Speeded-up Tracking of Events", *BMVC* 2020. Code: github.com/ialzugaray/haste (MIT licence; commit 955c80a used for the `upstream` option), a JPL-modified copy vendored in `include/x/haste/`. Template/initialization constants are cited from the code: vendored `kEventWindowSize` = 97, `kPatchSize` = 31 (`include/x/haste/tracking/hypothesis_tracker.hpp`, lines 38–43); upstream `kEventWindowSize` = 193 (`include/haste/tracking/hypothesis_tracker.hpp`, line 38: `kTextureFactor` = 0.2). Page numbers in the paper were not checked.
- E. Mueggler, C. Bartolozzi, D. Scaramuzza, "Fast Event-based Corner Detection", *BMVC* 2017. SAE: Sec. 2, Eq. (2), p. 4. Corner test: Sec. 2, p. 5, Fig. 3. Code: github.com/uzh-rpg/rpg_corner_events.
- E. Mueggler, H. Rebecq, G. Gallego, T. Delbruck, D. Scaramuzza, "The Event-Camera Dataset and Simulator", *IJRR* 36(2):142–149, 2017 (Shapes/Boxes 6DOF).
- J. Delmerico, T. Cieslewski, H. Rebecq, M. Faessler, D. Scaramuzza, "Are We Ready for Autonomous Drone Racing? The UZH-FPV Drone Racing Dataset", *ICRA* 2019 (outdoor_forward_1, DAVIS346).
- Z. Zhang, D. Scaramuzza, "A Tutorial on Quantitative Trajectory Evaluation for Visual(-Inertial) Odometry", *IROS* 2018 (4-DoF alignment for VIO).

---

# The X Library

Generic C++ library for vision-based navigation, with multi-sensor fusion capabilities for thermal, range, solar and GPS measurements.

See the [xWiki](https://github.com/jpl-x/x/wiki) for more information about [x](https://github.com/jpl-x/x/wiki/the-x-Library).
