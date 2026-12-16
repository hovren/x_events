# Multi-track HASTE tracker: design notes

**Status: implemented on branch `claude/multi-track-haste`** (on top of `claude/event-detector-haste` 843c232). The
plan below was written first and is kept as design notes. Section 0 lists what was built and where it differs from
the plan. Usage and contracts are in `README.md` ("Replacing the HASTE tracker") and `INTEGRATION.md` (section 4).

## 0. Implementation summary

| plan item | implemented as |
|---|---|
| 3.1 interface | `include/x/haste/event_track_manager.h`: `EventTrackManager` with `addTrack`/`removeTrack`/`pushEvent`. It got its own `TrackUpdateType { kRegular, kState, kLost }` instead of reusing `EventPatchTracker::Update`, because `kOutOfRange`/`kInitializing` are never reported. Optional `supportsFrameBootstrap`/`bootstrapTrack` and `name` were added |
| 3.2 hook | `virtual bool AsyncFeatureTracker::updatePatches(const Event&)`; the default is the upstream loop |
| 3.3 HasteTracker | `HasteTracker` **always** uses a manager; the per-patch code path is gone. `setTrackManager`, `setPatchTrackerFactory` (wraps in `PerPatchTrackManager`), `startTrack`/`stopTrack`/`applyUpdate`/`updatePatches`, `track_slot_` (id → slot). The default manager is created lazily on the first track, after the user had the chance to inject one |
| 3.3.4 timeout | min-heap `init_deadlines_` of (seed time, id) instead of a loop over all slots |
| 3.3.7 frame seeding | supported: `onInit` and `resetPatches` call `startTrack` |
| 3.4 ordering | timeouts and updates are applied **sorted by slot**. The plan said the order does not matter; it does, because discards fill `lost_indices_`, which decides the slots of the next seeds and thereby the order of the EKF matches. Timed-out tracks are removed from the manager before the event is pushed, as the stock loop never gave them that event |
| reference-time guard | implemented inside the managers (per-track reference time). This matters: with frame seeding, the text driver feeds events from before the first image, and the stock guard skipped those for patches seeded at the image time |
| KLT bootstrapping | the template construction moved into the HASTE wrapper (`bootstrapTrack`), because it needs HASTE internals. HasteTracker keeps the KLT step and passes the gradient as a callback |
| 5. reference manager | the default `HasteTrackManager` itself (`src/x/haste/haste_track_manager.cpp`) plus `x::makeHastePatchTracker` + `PerPatchTrackManager` (`--tracker haste-per-patch`) |
| (new) build without HASTE | `-DX_WITH_ORIGINAL_HASTE=OFF`: the wrapper TU is not compiled and no HASTE headers are installed; `X_WITH_ORIGINAL_HASTE=0/1` is exported |
| (new) upstream HASTE | `-DX_ORIGINAL_HASTE_SOURCE=upstream -DX_HASTE_UPSTREAM_DIR=...`: the same wrapper around an unmodified github.com/ialzugaray/haste (955c80a); float timestamps are rebased |
| (new) toy multi-track example | `examples/grid_centroid_track_manager.h` (`--tracker grid-centroid`) |

Verification (all `pose.csv` compared with `cmp`):
- **Text driver, Shapes, against the per-patch implementation (843c232):** bit-identical for
  - frame seeds (MPE 1.21 %);
  - eFAST event seeds (MPE 1.16 %), where `event_tracks.csv` and `haste_feature_events.csv` are identical too;
  - `haste-per-patch`, in both seeding modes;
  - `haste_bootstrap_from_frames: true`.
- **Toy trackers:** `grid-centroid` == `centroid`, also in a build without the original HASTE.
- **Rosbag:** see the README.
- **Upstream HASTE** (Shapes, text driver): MPE 1.44 % with frame seeds, 1.55 % with event seeds.

Two bugs were found and fixed along the way:
- **Frame-free blank image:** it had uninitialized tile sizes, which made `TiledImage::setTileForFeature` loop
  forever when no image was ever fed (README changes table, row 17).
- **Upstream time rebasing:** it used a NaN sentinel, which `-ffinite-math-only` broke.

## 1. Goal

Today each seed gets its own `EventPatchTracker` object (`HastePatch::hypothesis_tracker_`,
`include/x/haste/haste_patch.h` line 87). `AsyncFeatureTracker::processEvents` passes **every event to every active
patch** (`src/x/eklt/async_feature_tracker.cpp` lines 117–120):

```cpp
for (AsyncPatch* patch: getActivePatches())        // allocates a vector per event
  did_some_patch_change |= updatePatch(*patch, ev);  // → patch.hypothesis_tracker_->pushEvent(ev)
```

The goal is to support a HASTE version that keeps **one object with an internal list of active tracks**. It would:
- get each event **once**;
- decide internally which tracks it affects, e.g. with a spatial grid instead of an O(N) loop;
- report the resulting per-track updates.

## 2. What stays the same

The following do not need to change, as long as the steps below are followed:
- **The slot pool and the patch objects.** `HasteTracker::patches_` (fixed size `haste_max_corners`),
  `lost_indices_`, the `HastePatch` track history (`AsyncPatch::track_hist_`), `getActivePatches()`,
  `needsNewFeatures()`, `onPostEvent()` and the detector interface.
- **The EKF interface.** `AsyncFeatureInterpolator::getMatchListFromPatches` reads the patches' track histories
  and keys its state by **`AsyncPatch::getId()`** (`src/x/eklt/async_feature_interpolator.cpp` lines 141 and 206).
  Each `HastePatch` therefore remains the EKF-side identity of a track. The multi-track tracker only *drives*
  the patches, it does not replace them.
- **The other frontends.** EKLT (`EkltTracker`) and the frame-based xVIO are not touched.

## 3. What needs to change

### 3.1 New interface: `include/x/haste/event_track_manager.h`

```cpp
namespace x {
  struct TrackUpdate {
    int id;                                   // the id given to addTrack()
    EventPatchTracker::Update type;           // reuse kInitializing / kRegular / kState (kOutOfRange never reported)
    double t, x, y, theta;                    // state after the update (as t()/x()/y()/theta() today)
  };

  class EventTrackManager {
   public:
    virtual ~EventTrackManager() = default;
    // Start a track at the seed. Events with ts >= t that are pushed after this call belong to it.
    virtual void addTrack(int id, double t, double x, double y, double theta) = 0;
    // Stop a track (out of view, outlier, init timeout, ...). Must be idempotent; the id is never reused.
    virtual void removeTrack(int id) = 0;
    // Process one event; append one entry for every track the event changed or confirmed.
    virtual void pushEvent(const Event &e, std::vector<TrackUpdate> &updates) = 0;
  };
  using EventTrackManagerPtr = std::shared_ptr<EventTrackManager>;
}
```

Design decisions:
- **Track identity: use the patch id (`HastePatch::getId()`) as the track id, not the slot index.** Slots are
  reused after a discard (`lost_indices_`), but `assignNewId()` (`include/x/eklt/async_patch.h` line 62) gives
  every `reset()` a new, never-reused id. With ids, a late update for an already-removed track cannot land on the
  new seed in the same slot.
- **Map ids back to slots.** Keep `std::unordered_map<int,int> track_slot_` in `HasteTracker`. Add an entry when
  seeding and erase it in `discardPatch`.
- **No `kOutOfRange` entries.** The manager reports only tracks the event affected; this is where the speed-up
  comes from. `kInitializing` entries are optional, because HasteTracker ignores them, as it does today.
- **Track loss is optional.** If the user's HASTE can decide a track is lost, add an `Update::kLost`. HasteTracker
  then calls `discardPatch`, which calls `removeTrack`; that is why `removeTrack` must be idempotent.

### 3.2 `AsyncFeatureTracker`: make the per-event patch loop overridable

In `include/x/eklt/async_feature_tracker.h` add:

```cpp
/** Fork extension: update all patches with one event; returns true if some patch changed. */
virtual bool updatePatches(const Event &ev) {
  bool changed = false;
  for (AsyncPatch* patch: getActivePatches())
    changed |= updatePatch(*patch, ev);
  return changed;
}
```

In `processEvents` (`src/x/eklt/async_feature_tracker.cpp` lines 117–120), replace the loop with
`did_some_patch_change |= updatePatches(ev);`. The default implementation is the current loop, so EKLT and
stock HASTE stay bit-identical.

An alternative that needs no base-class change also works: call `manager->pushEvent` from `HasteTracker::onEvent`,
which already runs once per event before the loop, then cache the updates per id and read them back in
`updatePatch`. It still costs the O(N) loop over all patches per event, and it splits the logic over two places, so
the virtual hook is preferred.

### 3.3 `HasteTracker` (`include/x/haste/haste_tracker.h`, `src/x/haste/haste_tracker.cpp`)

1. **Setter.** Add `void setTrackManager(EventTrackManagerPtr m)` and a member `track_manager_`, next to
   `setPatchTrackerFactory`. It must be called after `setUp()`, like the other setters.
   - In `setParams`, or in the setter itself, throw if `haste_bootstrap_from_frames` is true. The KLT bootstrap
     (`bootstrapFeatureKLT`, line 409) needs a per-patch `HasteEventPatchTracker`.
   - Also throw if a patch-tracker factory is set as well. The two modes are mutually exclusive.
2. **Factor out the update logic.** Move the body of `updatePatch` (lines 219–280) into
   `bool applyUpdate(HastePatch &patch, EventPatchTracker::Update type, double t, double x, double y)`. That body
   covers:
   - `kRegular` → `confirmLastPosition`, and `kState` → `updateCenter`;
   - on the first `kState`: `haste_running_`, `t_haste_init_`, the statistics, the "init" log row and Fix A;
   - `shouldDiscard` → `discardPatch`.

   `updatePatch` then becomes: lost and time checks → timeout check → `pushEvent` → `applyUpdate` with
   `t()/x()/y()`. Both modes share this code, so their logs and statistics stay identical.
3. **Override `updatePatches`** (manager mode only; otherwise call the base implementation):

   ```cpp
   bool HasteTracker::updatePatches(const Event &ev) {
     if (!track_manager_) return AsyncFeatureTracker::updatePatches(ev);
     checkInitTimeouts(ev.ts);                 // see 4.
     updates_.clear();                         // member vector, reused (no per-event allocation)
     track_manager_->pushEvent(ev, updates_);
     bool changed = false;
     for (const auto &u : updates_) {
       auto it = track_slot_.find(u.id);
       if (it == track_slot_.end()) continue;  // track already discarded
       HastePatch &p = patches_[it->second];
       if (p.lost_ || p.getCurrentTime() > ev.ts) continue;   // same guard as updatePatch
       changed |= applyUpdate(p, u.type, u.t, u.x, u.y);
     }
     return changed;
   }
   ```

4. **Init timeout.** Today it is checked per patch inside `updatePatch` (lines 224–231), i.e. for every active
   patch on every event. In manager mode, loop once per event over the slots that are not lost and not
   `haste_running_` (at most `haste_max_corners`, i.e. 60), with the same condition. Discard through
   `discardPatch`, which calls `removeTrack`. Checking every event preserves the exact timing.
5. **Seeding** (`detectAndSeedFeatures`, lines 133–145). After `patch.reset(f.pt, f.t)`:
   - in manager mode: `track_slot_[patch.getId()] = index; track_manager_->addTrack(patch.getId(), f.t, x, y, 0);`
     leave `hypothesis_tracker_` null;
   - otherwise: `createHypothesisTracker` as today.
6. **Discarding** (`discardPatch`, line 495). In manager mode, before marking the patch lost, call
   `track_manager_->removeTrack(patch.getId())` and `track_slot_.erase(patch.getId())`.
   - This single place covers every discard path: out of view (`shouldDiscard`), the interpolator's outlier
     rejection (`processEvents` lines 160 and 172), the init timeout and an optional `kLost`.
7. **Frame-based seeding** (`initPatches`, `addFeatures`, `resetPatches`, lines 159–371). These create per-patch
   trackers from images. Either reject manager mode when `haste_event_detection` is false (simplest), or add the
   same `addTrack` call there.

### 3.4 Event-ordering details the manager must reproduce

These matter for matching today's results:
- **First event of a new track.** A track seeded during `onPostEvent()` of event *k* (`t = t_end = ts_k`) must
  first see event *k+1*, which is what the per-patch trackers do today. `addTrack` is called after event *k* was
  pushed, so "events pushed after `addTrack`" is the natural rule. Events with `ts == t` must still be accepted.
- **One event can update several tracks.** Patches overlap: `haste_detection_min_distance` = 8 px while the patch
  is 31 px. Today every overlapping patch receives the event, and the manager must report an update for each of
  them.
- **Order within one event does not matter.** In `updatePatch` no patch's update depends on another patch's, so
  the order of `updates` for a single event does not affect `pose.csv`. Only the row order of the logs may differ.
- **Removal before the next event.** `removeTrack` can be called from inside the update loop (`applyUpdate` →
  `shouldDiscard`), between events (outliers) or during seeding. The manager must handle it at any of these points
  between `pushEvent` calls.

### 3.5 Library API and examples

- Export the new header via the existing `install(DIRECTORY include/ ...)`; no CMake change is needed beyond that.
- **`examples/run_dataset.cpp`:** add `--patch_tracker manager-haste` (see 5.) and, later, the user's manager.
- **Docs:** add a short section to `README.md` ("Replacing the HASTE tracker") and to `INTEGRATION.md` section 4.

## 4. Pitfalls

- **One translation unit:** the vendored HASTE headers are single-TU (`INTEGRATION.md` section 4). If the user's
  multi-track HASTE is a modification of the vendored code, either give it its own namespace or replace the
  vendored files in place. In the latter case, `makeHastePatchTracker` and `HasteEventPatchTracker` (end of
  `haste_tracker.cpp`) must still compile, or be removed together with the per-patch mode.
- **Time base:** the manager may keep its own global time, but `TrackUpdate::t` must be **per track** and must not
  decrease for a given id. `AsyncPatch::track_hist_` and the interpolator assume per-track monotone time.
- **`haste_patch_size`:** it only sets the detection border. Set it to the manager's patch size.
- **Lost-track loop:** don't call `discardPatch` from inside the manager. Report `kLost` and let HasteTracker
  discard, otherwise `removeTrack` re-enters the manager during its own `pushEvent`.

## 5. Verification plan

1. **Reference manager:** write `examples/per_patch_track_manager.h`, an `EventTrackManager` that keeps a
   `std::map<int, EventPatchTrackerPtr>` built with `x::makeHastePatchTracker` and forwards each event to all of
   its trackers. Include it only from the TU that already includes the HASTE headers, or make it a `.cpp` in libx
   next to `makeHastePatchTracker`. It must report `kRegular`/`kState` exactly as `updatePatch` handles them.
2. **Manager path matches today:** `run_dataset --patch_tracker manager-haste` on Shapes (text) with
   `overrides_event_detection.yaml` must give a **`pose.csv` bit-identical** to `--patch_tracker haste`, with
   MPE 1.16 %. Do the same with stock params (frame seeding, if step 3.3.7 supports it), MPE 1.21 %. If they
   differ, check 3.4.
3. **Hook changes nothing:** the catkin build with stock params still reproduces `results/shapes_stock_v3`
   bit-identically.
4. **User's manager:** compare MPE and the seed→init statistics (`eval_traj.py`) against the baselines in
   `INTEGRATION.md` section 7. Also report the per-event cost: the wall time of `processEventsMeasurement`, or
   `events.csv` with `--event_logs`.

## 6. Effort estimate

About 150–250 lines in total:
- interface header: ~40;
- `AsyncFeatureTracker` hook: ~10;
- `HasteTracker` refactor, manager path, timeout, seed and discard: ~100;
- reference manager and `run_dataset` switch: ~60;
- docs.

The per-patch mode, EKLT and xVIO are unaffected by construction (default `updatePatches`).
