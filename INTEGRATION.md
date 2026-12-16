# Integration handoff: your own event-based detector and HASTE tracker

This file is for whoever plugs the user's own **event-based feature detector** and their own **HASTE tracker**
version into this fork. The user-facing summary and results are at the top of `README.md`; this file has the
implementation details, exact plug-in points, pitfalls, commands and baselines.

Branches on `github.com/hovren/x_events` (fork of `jpl-x/x_events`, based on `fe2facf`):
- `claude/event-detector-haste`: event-based detection, library build, per-seed tracker interface.
- **`claude/multi-track-haste`** (this file's version): on top of that, the **multi-track tracker interface**.
  HasteTracker drives one `EventTrackManager`, the original HASTE is behind a thin wrapper, and libx can be built
  without it (`X_WITH_ORIGINAL_HASTE=OFF`). **Use this branch for integrating your own (multi-track) HASTE.**

Never push to `upstream` (`jpl-x/x_events`).

## 1. What the user's pipeline needs (requirements this fork implements)

- New features are found by the user's detector on a **50 ms window of past events** (`haste_det_window_s`,
  configurable), not event by event and not from frames.
- **Seed timestamp = timestamp of the last event of the detection window** (`t_end`).
- No templates are given: **HASTE builds the template itself** from the events after the seed (**non-centred,
  future-only initialization**).
- The frontend detects new features when needed; frames are not needed (frame-free mode).

## 2. Architecture (where things happen)

```
HASTEVIO (include/x/haste/haste_vio.h, src/x/haste/haste_vio.cpp)
 ├─ processImu / processImageMeasurement / processEventsMeasurement   (EKF propagation, image buffering, events)
 └─ HasteTracker haste_tracker_  (include/x/haste/haste_tracker.h, src/x/haste/haste_tracker.cpp)
     ├─ derives from AsyncFeatureTracker (src/x/eklt/async_feature_tracker.cpp): per-event loop
     │     for each event: onEvent(e) → updatePatches(e) → EKF match lists → onPostEvent()
     ├─ patches_: fixed pool of haste_max_corners HastePatch slots (include/x/haste/haste_patch.h);
     │     lost_indices_ = free slots. The pool must never be resized (discardPatch computes indices from addresses).
     │     A patch's id (getId()) is its track id: track_slot_ maps id → slot.
     ├─ detector_: EventFeatureDetector (include/x/haste/event_feature_detector.h)      ← user's detector goes here
     └─ track_manager_: ONE EventTrackManager for all tracks
           (include/x/haste/event_track_manager.h)                                       ← user's HASTE goes here
           default: original HASTE via makeHasteTrackManager (src/x/haste/haste_track_manager.cpp)
 EKF updates: AsyncFeatureInterpolator (src/x/eklt/async_feature_interpolator.cpp) interpolates the asynchronous
 tracks to the EKF update times (Mahlknecht et al. 2022, Sec. III-C); x_evaluate's HASTE params use
 haste_ekf_feature_interpolation: nearest-neighbor.
```

Event-detection flow in `src/x/haste/haste_tracker.cpp` (function names, since line numbers drift):
1. `HasteTracker::setParams`: when `haste_event_detection` is true, it enables frame-free mode
   (`setFrameFree`) and creates the detector with `makeEventFeatureDetector(params)`, unless one was injected.
2. `HasteTracker::onEvent`:
   - On the first event it creates the slot pool, with all slots lost.
   - It keeps `det_window_`, a `std::deque<Event>` with the events in `[t − haste_det_window_s, t]`.
   - It calls `detector_->addEvent(e)`.
3. `HasteTracker::onPostEvent`: it calls `detectAndSeedFeatures(t_end)` only if all of these hold:
   - the window is full (≥ `haste_det_window_s` since the first event);
   - at least `haste_det_min_interval_s` has passed since the last detection;
   - the window has at least `haste_det_min_events` events;
   - there are free slots;
   - `needsNewFeatures()` is true. That is the stock rule (free slots > `haste_max_corners − haste_min_corners`),
     optionally OR fewer than `haste_det_min_running` initialized patches.
4. `HasteTracker::detectAndSeedFeatures`:
   - It calls `detector_->detect(det_window_, t_end, active_centres, max_n = #free slots,
     haste_detection_min_distance, border = (haste_patch_size−1)/2)`.
   - For each returned feature: `patch.reset(f.pt, f.t)` (new patch id), then `startTrack(slot)`, which calls
     `track_manager_->addTrack(id, f.t, x, y, 0)`. The default tracker is created there on first use.
   - It logs a "seed" row.
5. `HasteTracker::updatePatches(e)`, once per event:
   - **Init timeouts:** `init_deadlines_` is a min-heap of `(seed time, id)`. A seed that has not initialized
     within `haste_init_timeout_s` is removed from the tracker *before* the event is pushed and discarded below.
   - **Tracking:** `track_manager_->pushEvent(e, updates_)`.
   - **Applying, in slot order:** the timeouts and updates are sorted by slot and applied (`applyUpdate`), as the
     upstream per-patch loop did. This keeps `lost_indices_`, and thereby seeding and EKF match order, identical.
     `applyUpdate` does:
     - `kRegular`: `confirmLastPosition(t)`;
     - `kState`: `updateCenter(t, (x, y))`;
     - `kLost`: `discardPatch`.
   - The first `kState` marks the patch as initialized (`haste_running_`, `t_haste_init_`) and logs an "init" row.
     With `haste_fix_init_track` (Fix A, off by default), the track restarts at the init point.
6. `HasteTracker::discardPatch` calls `stopTrack` (`removeTrack(id)`), frees the slot, and logs a "lost" row if the
   patch had initialized. It is used for every discard: out of view, EKF outlier, timeout and `kLost`.
7. The destructor prints a `[HASTE] detections: …, seeded: …, HASTE-initialized: …, mean seed->init latency: …`
   summary line.

## 3. Plugging in the detector

Interface (`include/x/haste/event_feature_detector.h`):

```cpp
struct DetectedFeature { cv::Point2d pt; double t; double score = 0.0; };
class EventFeatureDetector {
 public:
  virtual void addEvent(const Event &e) {}               // every event, before the trackers see it (optional)
  virtual std::vector<DetectedFeature> detect(const std::deque<Event> &window, double t_end,
                                              const std::vector<cv::Point2d> &active, int max_n,
                                              int min_distance, int border) = 0;
};
```

Contract:
- **Window:** `window` holds every event with `ts ∈ [t_end − haste_det_window_s, t_end]`, oldest first.
  `t_end == window.back().ts`.
- **Coordinates:** `Event` is `{uint16_t x, y; double ts; bool polarity}` in **distorted (raw sensor) pixel
  coordinates**. Return `pt` in the same frame; undistortion happens later in the EKF.
- **Seed time:** **set `f.t = t_end`** for every feature. That is the user's convention. The patch tracker then
  only uses events with `ts ≥ t_end`, which gives non-centred initialization.
- **Spacing:** keep `pt` at least `min_distance` px from every point in `active` and from each other. `active`
  holds the patches that are tracking or still initializing. Keep `pt` at least `border` px from the image edge.
- **Count:** return at most `max_n` features, best first. Extra features are ignored.
- **Calls:** `detect()` runs synchronously inside the event loop. Its wall time is logged to
  `haste_detections.csv`.

Two ways to install it:
- **A, injection (no change to libx):** after `vio.setUp(params)`, call
  `vio.getHasteTracker().setEventFeatureDetector(std::make_unique<MyDetector>(...));`. An injected detector
  survives later `setParams` calls.
  - `haste_event_detection: true` is still required, because otherwise `onEvent` and `onPostEvent` return early.
  - `examples/run_dataset.cpp` is the place to add a `--detector` switch for this.
- **B, register in the factory:** add a branch to `makeEventFeatureDetector` in
  `src/x/haste/event_feature_detector.cpp`, add the source to `CMakeLists.txt` (the `add_library` list), and
  select it with `haste_detector_type: <name>`.
  - This also works in the catkin build, i.e. `x_evaluate`'s `evaluate` binary on rosbags, which cannot inject.
  - New params go into `Params` in `include/x/vio/types.h`, with a default that keeps stock behaviour, and are
    loaded in `loadHasteParams` in `include/x/vio/parameter_loader.h`. Use the optional `getParam` pattern
    already there: do not AND them into `success`, or old yaml files fail.

Reference implementation: the eFAST stand-in in `src/x/haste/efast_detector.cpp`. It is a port of
`uzh-rpg/rpg_corner_events` (commit e6c8862, `fast_detector.cpp`; Mueggler, Bartolozzi, Scaramuzza, BMVC 2017,
SAE Eq. (2) p. 4, corner test p. 5 / Fig. 3). It uses `addEvent` to keep the per-polarity SAE and only scores
corner events of the last `haste_efast_window_s` = 10 ms, then reports them all with `t = t_end`, which fakes the
50 ms window convention. Its greedy min-distance selection can be reused.

## 4. Replacing the HASTE tracker

HasteTracker drives **one** `x::EventTrackManager` (`include/x/haste/event_track_manager.h`; read the contract
comment at its top):
(design notes and how the implementation was verified: `MULTI_TRACK_TRACKER.md`)

```cpp
enum class TrackUpdateType { kRegular, kState, kLost };
struct TrackUpdate { int id; TrackUpdateType type; double t, x, y, theta; };
class EventTrackManager {
 public:
  virtual void addTrack(int id, double t, double x, double y, double theta) = 0;
  virtual void removeTrack(int id) = 0;                                  // idempotent
  virtual void pushEvent(const Event &e, std::vector<TrackUpdate> &updates) = 0;
  virtual bool supportsFrameBootstrap() const { return false; }         // optional (KLT template bootstrapping)
  virtual void bootstrapTrack(int id, double t, double x, double y, double flow_angle, double flow_magnitude,
                              const GradientSampler &gradient);          // throws by default
  virtual std::string name() const;
};
```

There are three ways to install a tracker, all after `vio.setUp(params)` and before the first event or image:
- **Your multi-track tracker:** `vio.getHasteTracker().setTrackManager(std::make_shared<MyTracker>(...))`. This is
  what the user's multi-track HASTE should implement. `examples/grid_centroid_track_manager.h` is a complete
  template: tracks in a hash map plus a uniform grid, so that an event is only matched against tracks in its own
  and the adjacent cells.
- **Per-seed objects:** `setPatchTrackerFactory(factory)` with an `x::EventPatchTracker`
  (`include/x/haste/event_patch_tracker.h`). HasteTracker wraps it in an `x::PerPatchTrackManager`
  (`include/x/haste/per_patch_track_manager.h`), which passes every event to every tracker.
- **Default** (nothing installed): `x::makeHasteTrackManager(params)`, the original HASTE of type
  `haste_tracker_type` (x_evaluate uses `haste-correlation-star`). It only exists with `X_WITH_ORIGINAL_HASTE=ON`.
  Without it, the first seed throws with an explanation.

Contract summary (details in the header):
- **Ids:** `addTrack(id, t, x, y, theta)` comes at the seed, `t = t_end`. `id` is the patch id: unique and never
  reused.
- **Events:** `pushEvent` gets every event once, in time order, in distorted pixel coordinates. Report only the
  tracks the event changed (`kState`) or used without a change (`kRegular`). Report nothing for ignored events or
  while a template is being built. The order of the reported updates does not matter.
- **Reference-time guard:** a track ignores events older than its reference time. That is the seed time, then the
  `t` of its last reported update. This reproduces the stock `patch.getCurrentTime() > event.ts` check. It is
  needed for exact equivalence when events arrive behind already processed images: with frame seeding, the text
  driver feeds events from before the first image.
- **Initializing:** the vendored HASTE needs `kEventWindowSize` = **97** in-patch events (1 + 2·⌊0.1·31²/2⌋;
  `include/x/haste/tracking/hypothesis_tracker.hpp` lines 38–43). Upstream HASTE needs **193**: `kTextureFactor` =
  0.2, `include/haste/tracking/hypothesis_tracker.hpp` line 38 at commit 955c80a. An earlier version of these notes
  attributed 193 to a commented-out `types.hpp`; that was wrong.
- **First state:** the first `kState` marks initialization. Its `t` is the init time for the latency statistics;
  HASTE uses the time of the middle event of its window.
- **Time:** `t` must never decrease for a given track.
- **Loss:** report `kLost` to give up a track. HasteTracker then discards it and calls `removeTrack`. Do not call
  back into HasteTracker from the manager.
- **Removal timing:** `removeTrack` comes between `pushEvent` calls (never during one), for out-of-view tracks, EKF
  outliers, init timeouts and `kLost`.

The original HASTE behind the interface (`src/x/haste/haste_track_manager.cpp`, a thin wrapper; the HASTE code is
not modified):
- **`HasteTrackManager`:** `std::map<id, {HASTE tracker, reference time, awaiting_bootstrap}>`. It passes every
  event to every track, with the same `pushEvent(ts, x, y)` call and enum mapping as the stock per-patch code.
- **Template bootstrapping:** `bootstrapTrack` holds the template construction that used to be in
  `HasteTracker::bootstrapFeatureKLT`, because it uses HASTE internals (`initializeTrackerWithTemplate`,
  `event_window().middleEvent()`). HasteTracker keeps the KLT step and passes the image gradient as a
  `GradientSampler`.
- **`HastePatchTracker`:** one HASTE tracker as an `EventPatchTracker` (`x::makeHastePatchTracker`).
- **Source switch:** with `-DX_ORIGINAL_HASTE_SOURCE=upstream -DX_HASTE_UPSTREAM_DIR=<checkout>` the same file
  compiles against an unmodified upstream HASTE. It rebases timestamps, because upstream `Scalar` is `float`; see
  upstream `hypothesis_tracker.hpp` lines 21–26. Upstream has no bootstrapping.

Pitfalls:
- **One translation unit:** the HASTE headers (`include/x/haste/{core,tracking}/*.hpp`) define non-inline functions,
  so `haste_track_manager.cpp` is the only file of libx that includes them. A second including `.cpp` gives
  multiple-definition link errors.
- **Same namespace:** your HASTE version in the same namespace (`haste::…`) linked with a libx that contains the
  original is an ODR violation. Either build libx with **`-DX_WITH_ORIGINAL_HASTE=OFF`** (no `haste::` symbols, no
  HASTE headers installed; verified with `nm`), or put your version in its own namespace and keep the original for
  A/B comparisons.
- **Frame bootstrapping:** `haste_bootstrap_from_frames: true` throws unless the tracker supports it, which only the
  vendored HASTE does. It must be false for event detection anyway.
- **Patch size:** `haste_patch_size` (31) is only used by HasteTracker for the detection `border` (and in the
  frame-based paths). Set it to your tracker's patch size.
- **Toy trackers:** `examples/centroid_patch_tracker.h` (per seed) and `examples/grid_centroid_track_manager.h`
  (multi-track) show the plumbing. They are not usable for VIO (277 % MPE).
- **Compiler flags:** libx is compiled with `-O3 -funsafe-math-optimizations -ffinite-math-only`, which the examples
  inherit when built in-tree.
  - Don't use NaN or infinity as sentinels in tracker code compiled with these flags. `std::isfinite` is optimized
    away, which broke the first version of the upstream time rebasing.
  - Expect last-bit differences between a tracker compiled with and without them.

## 5. Parameters (all optional; defaults keep stock behaviour)

Set in yaml next to the x_evaluate params (see `tools/haste_event_detection/overrides_event_detection.yaml`):

| key | default | used in the event-seed runs | meaning |
|---|---|---|---|
| `haste_event_detection` | false | true | event-based seeding + frame-free mode |
| `haste_detector_type` | efast | efast | factory key for `makeEventFeatureDetector` |
| `haste_det_window_s` | 0.05 | 0.05 | detection window; seed t = window end |
| `haste_det_min_interval_s` | 0.05 | 0.05 | minimum time between detections |
| `haste_det_min_events` | 1000 | 1000 | minimum number of events in the window |
| `haste_det_min_running` | -1 | -1 | also detect if fewer initialized patches (off if ≤ 0) |
| `haste_init_timeout_s` | -1 | 0.5 | discard seeds not initialized after this time (needs `haste_bootstrap_from_frames: false`) |
| `haste_fix_init_track` | false | false | Fix A: start the track at HASTE init (worse in 3 of 4 tests) |
| `haste_efast_window_s` | 0.01 | 0.01 | eFAST stand-in only |
| `haste_efast_min_score` | 3 | 3 | eFAST stand-in only |

The relevant stock keys are `haste_max_corners` (60), `haste_min_corners` (45), `haste_detection_min_distance` (8),
`haste_patch_size` (31), `haste_tracker_type` and `haste_ekf_feature_interpolation` (nearest-neighbor). Values are
from `x_evaluate/params_rpg_davis.yaml`.

## 6. Build and run

Machine layout used here, with `ROOT=/home/user/jpl-x`:
- Repos: `ROOT/x_events` (this fork) and `ROOT/x_evaluate`.
- Catkin workspace: `ROOT/ws/src/{x → x_events, x_evaluate, dvs_msgs, shims}`.
- Data: `ROOT/data`.
- Results: `ROOT/results`.

Everything builds inside the Docker image `xevents-noetic` (Ubuntu 20.04, ROS Noetic, Eigen 3.4, easy_profiler).
`tools/build/Dockerfile` defines the image and `tools/build/run.sh` runs commands in it. Restart the Docker daemon
if needed with `(nohup dockerd > /tmp/dockerd.log 2>&1 &)`.

```bash
# catkin build (rosbag evaluation through x_evaluate's `evaluate`)
ROOT=/home/user/jpl-x x_events/tools/build/run.sh "catkin build x x_evaluate"
T=$ROOT/x_events/tools/haste_event_detection
ROOT=$ROOT x_events/tools/build/run.sh "$T/run_sequence.sh shapes_6dof $ROOT/results/shapes_mine $T/overrides_event_detection.yaml haste_detector_type=mine"
python3 $T/eval_traj.py $ROOT/results/shapes_mine        # MPE and seed/init statistics
# run_sequence.sh sequences: shapes_6dof, boxes_6dof, outdoor_forward_1, outdoor_forward_1_moving; FRONTEND=XVIO|HASTE

# plain CMake library + examples (inside the container: docker run --rm -v $ROOT:$ROOT -w $ROOT xevents-noetic bash -c "...")
cmake -S x_events -B build-lib -DX_USE_CATKIN=OFF -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=$ROOT/install-x
cmake --build build-lib -j && cmake --install build-lib
cmake -S x_events/examples -B build-ext -DCMAKE_PREFIX_PATH=$ROOT/install-x && cmake --build build-ext -j
build-ext/run_dataset --data $ROOT/data/ecd_txt/shapes_6dof --time_offset 1468939993.067416 \
  --params $ROOT/results/shapes_evdet_v2/params_in.yaml --event_logs --output $ROOT/results/lib_shapes_mine
build-ext/haste_api_smoke_test $ROOT/results/shapes_evdet_v2/params_in.yaml   # synthetic moving square; exit 0 and "initialized" > 0
```

Notes:
- **Params files:** `run_dataset` reads the `params_in.yaml` that `run_sequence.sh` writes, i.e. the base
  x_evaluate params, the initial state and the overrides merged by `make_params.py`.
- **Time offset:** the ECD text timestamps are relative. `--time_offset` maps them to the bag epoch, so the bag
  initial states still apply.
- **`run_dataset` options:**
  - `--tracker haste|haste-per-patch|centroid|grid-centroid` selects the tracker (`--patch_tracker` is an alias).
    Add your own tracker and detector here.
  - `--frontend HASTE|XVIO|EKLT`.
  - `--event_packet_s` (0.035, as in the ECD bags).
  - `--from`/`--to`.
- **Outputs:** `pose.csv`, `gt.csv`; with `--event_logs` also `haste_detections.csv` (t_end, n_window_events,
  n_requested, n_detected, wall_time_ms) and `haste_feature_events.csv` (type ∈ seed/init/timeout/lost, id, t,
  t_seed, x, y, dt).
- **Metric:** `eval_traj.py` computes MPE = mean position error / GT path length · 100, after a 4-DoF (position
  + yaw) Umeyama alignment on GT time [3 s, 8 s], as x_evaluate does.

Data on this machine:
- `ROOT/data/rpg_davis_data/{shapes,boxes}_6dof.bag` (ECD, Mueggler et al. IJRR 2017).
- `ROOT/data/fpv/outdoor_forward_1_davis_with_gt.bag` (UZH-FPV, Delmerico et al. ICRA 2019).
- `ROOT/data/ecd_txt/shapes_6dof/`: the text format, time offset 1468939993.067416.

The container is ephemeral. Re-download if the data are missing:
- `https://rpg.ifi.uzh.ch/datasets/davis/{shapes,boxes}_6dof.bag`
- `https://rpg.ifi.uzh.ch/datasets/davis/shapes_6dof.zip`, the text format; unzip it to `data/ecd_txt/shapes_6dof`.
- `http://rpg.ifi.uzh.ch/datasets/uzh-fpv-newer-versions/v3/outdoor_forward_1_davis_with_gt.bag`

## 7. Baselines to compare against (MPE %, 60 s sequences)

Rosbag (`evaluate`):

| run | Shapes 6DOF | Boxes 6DOF |
|---|---|---|
| paper Table II, KLT-VIO / HASTE-VIO / EKLT-VIO (Mahlknecht et al. 2022) | 1.80 / 2.35 / 0.60 | 0.97 / 2.03 / 0.84 |
| xVIO (frames) | 1.82 | 0.97 |
| HASTE stock (frame seeds) | 1.10 | 2.14 |
| HASTE stock + Fix A | 0.83 | 3.08 |
| **HASTE + eFAST event seeds** (overrides_event_detection.yaml) | **1.03** | **0.57** |
| HASTE + eFAST event seeds + Fix A | 1.26 | 0.80 |

Seed and init statistics for the eFAST event seeds:
- Shapes: 9312 of 36964 seeds initialized; median seed→init latency 2.1 ms (p90 5.5 ms); 14 timeouts.
- Boxes: 32457 of 40416 seeds initialized; median latency 1.0 ms.

ROS-free `run_dataset`, Shapes text data:

| run | MPE |
|---|---|
| xVIO | 1.31 |
| HASTE stock | 1.21 |
| `haste-per-patch` | 1.21 (bit-identical to stock) |
| eFAST seeds | 1.16 (9260 seeds, median latency 2.1 ms) |
| centroid | 277 (diverges) |

Bag and text differ only in processing order: the bags recorded messages late (images ≈32 ms, IMU ≈10 ms, events
≈7 ms), and the driver processes in timestamp order.

UZH-FPV outdoor_forward_1:
- xVIO works: 2.98 % from the first GT sample, 1.32 % from motion onset.
- **Every HASTE variant diverges, including stock HASTE-VIO with frame seeds**, so this is a HASTE-VIO/parameter
  limitation, not an event-detection one. eFAST finds few seeds there (1408 of 12637 initialized).
- Don't judge the user's detector on FPV without first getting stock HASTE-VIO to work there.

## 8. Verification checklist after integrating

1. **Catkin build:** `catkin build x x_evaluate` succeeds, and the plain build, install and examples build too.
2. **Stock defaults unchanged:** with stock params (`haste_event_detection: false`), Shapes `pose.csv` and
   `event_tracks.csv` are bit-identical to `ROOT/results/shapes_stock_v3` (reference upstream run:
   `results/shapes_upstream`).
3. **Tracker paths unchanged:** `run_dataset --tracker haste-per-patch` is bit-identical to `--tracker haste`
   (compare `pose.csv` with `cmp`), and `--tracker grid-centroid` to `--tracker centroid`. Both pairs differ only
   in how the tracking is organized: per seed vs. multi-track.
4. **eFAST still reproduces:** eFAST event seeds still give Shapes ≈1.03 and Boxes ≈0.57 (bag). This checks
   that the integration did not break the default path.
5. **Smoke test:** `haste_api_smoke_test` exits 0 and reports initialized seeds. Running it under ASan
   (`-fsanitize=address`) was clean before.
6. **Seed timestamps:** in `haste_feature_events.csv`, every "seed" row has `t == t_seed ==` a detection's `t_end`
   in `haste_detections.csv`. The "init" `dt` (seed→init latency) should be a few ms; many timeouts mean the
   tracker gets too few in-patch events (detector seeds in low-texture areas).
7. **Report:** MPE on Shapes and Boxes against the table above, plus the seed→init statistics from `eval_traj.py`.

## 9. Known issues and gotchas

- **Upstream bug fixed here:** `AsyncFeatureInterpolator` dereferenced a null `event_perf_logger_`
  (`src/x/eklt/async_feature_interpolator.cpp`). Library users without loggers crashed before this fix.
- **Plain CMake mode:** `X_USE_CATKIN` defaults ON only when `CATKIN_DEVEL_PREFIX` is defined. The system ROS is
  found otherwise, so pass `-DX_USE_CATKIN=OFF` explicitly when in doubt. Plain mode sets `cmake_policy(VERSION
  3.16)`; without it (CMP0022) the exported target lost its Eigen include path.
- **Ceres:** the Ceres config rejects Eigen 3.4. CMake (plain mode and the catkin shim) locates `libceres`
  without it. Ceres is only used by the EKLT optimizer.
- **Single-TU HASTE headers:** see section 4.
- **FPV calibration:** the `fpv_outdoor_forward_overrides.yaml` calibration uses `cam1_q_ic` =
  −conj(quat(R_cam_imu)), i.e. the rotation of T_imu_cam. The initial attitude is the raw GT quaternion; a
  gravity-corrected attitude (a 15.7° change) made every frontend diverge.
- **Frame-free mode:** images are still accepted when `haste_event_detection` is on. Only the latest one is kept,
  for visualization. `getCurrentImage()` returns a blank image if none has arrived; this image now gets the tiling
  from `Params`.
- **Bug fixed on this branch:** before, the blank image had uninitialized tile sizes, and
  `TiledImage::setTileForFeature` (`src/x/vision/tiled_image.cpp` lines 179–185) could loop forever once the EKF
  managed tracks. It only affected runs that feed no images at all. The synthetic smoke test with the toy trackers
  hung on it; the rosbag and text runs always feed images and were not affected.
