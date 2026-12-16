//
// Per-seed event tracker interface (fork extension, see README.md "Replacing the HASTE tracker").
//
// HasteTracker drives one multi-track x::EventTrackManager (include/x/haste/event_track_manager.h). For trackers
// that are naturally one object per seed, implement this interface instead and install a factory; HasteTracker wraps
// it in an x::PerPatchTrackManager (include/x/haste/per_patch_track_manager.h), which passes every event to every
// active tracker:
//
//   vio.setUp(params);
//   vio.getHasteTracker().setPatchTrackerFactory(
//       [](double t, double x, double y, double theta, const x::Params &p) -> x::EventPatchTrackerPtr {
//         return std::make_shared<MyTracker>(t, x, y, theta);
//       });
//
// x::makeHastePatchTracker (include/x/haste/haste_track_manager.h) is one original HASTE tracker behind this
// interface (only with X_WITH_ORIGINAL_HASTE=ON).
//
// Contract (as relied upon by PerPatchTrackManager and HasteTracker::applyUpdate):
//   - The tracker is created at the seed: time t, position (x, y) in distorted pixel coordinates, orientation theta.
//   - pushEvent() is called for every event with ts >= the tracker's reference time (the seed time, then t() after
//     its last kRegular/kState), in time order.
//   - Return kOutOfRange for events the tracker ignores (e.g. outside its patch), kInitializing while it is still
//     building its template, kState when its state (t(), x(), y(), theta()) changed, and kRegular when the event
//     was used but the state did not change (the track's last position is then re-confirmed at time t()).
//   - The first kState marks the tracker as initialized (HastePatch::haste_running_). The returned t() is the time
//     the state refers to; it must not decrease.

#pragma once

#include <functional>
#include <memory>

#include <x/common/event_types.h>

namespace x {

  struct Params;

  class EventPatchTracker {
  public:
    enum class Update { kOutOfRange, kInitializing, kRegular, kState };

    virtual ~EventPatchTracker() = default;

    virtual Update pushEvent(const Event &event) = 0;

    virtual double t() const = 0;
    virtual double x() const = 0;
    virtual double y() const = 0;
    virtual double theta() const { return 0.0; }
  };

  using EventPatchTrackerPtr = std::shared_ptr<EventPatchTracker>;

  /**
   * Creates a tracker for a new patch, seeded at time t, position (x, y) and orientation theta.
   */
  using EventPatchTrackerFactory =
    std::function<EventPatchTrackerPtr(double t, double x, double y, double theta, const Params &params)>;

}
