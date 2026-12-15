//
// Per-patch event tracker interface (fork extension, see README.md "Replacing the HASTE tracker").
//
// HasteTracker manages a pool of patches (seeding, discarding, EKF interpolation); each patch owns one
// EventPatchTracker that consumes the events and reports the patch state. By default this is one of the vendored
// HASTE trackers (Alzugaray & Chli, BMVC 2020; include/x/haste/tracking/), wrapped by HasteEventPatchTracker.
// To use your own tracker, implement this interface and inject a factory:
//
//   vio.setUp(params);
//   vio.getHasteTracker().setPatchTrackerFactory(
//       [](double t, double x, double y, double theta, const x::Params &p) -> x::EventPatchTrackerPtr {
//         return std::make_shared<MyTracker>(t, x, y, theta);
//       });
//
// Contract (as relied upon by HasteTracker::updatePatch):
//   - The tracker is created at the seed: time t, position (x, y) in distorted pixel coordinates, orientation theta.
//   - pushEvent() is called for every event with ts >= the patch's current time, in time order.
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
