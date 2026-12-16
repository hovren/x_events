//
// Multi-track event tracker interface (fork extension, see README.md "Replacing the HASTE tracker" and
// INTEGRATION.md).
//
// HasteTracker keeps the pool of patches (seeding, discarding, EKF interpolation, logs) and drives ONE
// EventTrackManager that holds all active tracks. The manager receives every event exactly once and reports the
// tracks the event updated. HasteTracker always works through this interface:
//   - default: the original HASTE trackers behind a thin wrapper (x::makeHasteTrackManager,
//     include/x/haste/haste_track_manager.h; only if libx was built with X_WITH_ORIGINAL_HASTE=ON),
//   - per-seed tracker objects (x::EventPatchTracker) via x::PerPatchTrackManager / HasteTracker::setPatchTrackerFactory,
//   - your own multi-track implementation via HasteTracker::setTrackManager.
//
// Contract (as relied upon by HasteTracker, src/x/haste/haste_tracker.cpp):
//   - addTrack(id, t, x, y, theta): start a track at a seed: time t [s], position (x, y) in distorted pixel
//     coordinates (same frame as the events), orientation theta [rad]. Ids are unique and never reused
//     (they are the AsyncPatch ids the EKF side uses).
//   - removeTrack(id): stop a track. Called for tracks leaving the image, EKF outliers, init timeouts and tracks
//     the manager reported as kLost. Must accept ids that are unknown or already removed.
//   - pushEvent(e, updates): called once per event, in time order. Append one TrackUpdate for every track whose
//     state changed (kState) or that used the event without a state change (kRegular). Do not report events a
//     track ignores (out of range, still building its template). The order of the updates does not matter.
//   - Reference time: a track must ignore events older than its reference time, i.e. the seed time, then the time
//     t of the last kState/kRegular update reported for it (and the time passed to bootstrapTrack). This
//     reproduces the guard `patch.getCurrentTime() > event.ts` of the stock per-patch loop, which matters when
//     events arrive behind already processed images or events.
//   - The time t of a track's updates must not decrease.
//   - The first kState of a track marks it as initialized (HASTE: template built); this feeds the seed->init
//     statistics, the init timeout (haste_init_timeout_s) and Fix A (haste_fix_init_track).
//   - removeTrack may be called between any two pushEvent calls, but never during one. Do not call back into
//     HasteTracker from the manager; report kLost instead.
//

#pragma once

#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <x/common/event_types.h>

namespace x {

  struct Params;

  enum class TrackUpdateType {
    kRegular,  // the event was used, the state did not change (HasteTracker re-confirms the last position at t)
    kState,    // new state (t, x, y, theta)
    kLost      // the manager gave up the track; HasteTracker discards the patch (and calls removeTrack)
  };

  struct TrackUpdate {
    int id;
    TrackUpdateType type;
    double t;
    double x;
    double y;
    double theta;
  };

  /**
   * Samples the image log-gradient (d/dx, d/dy) at sub-pixel location (x, y), used by bootstrapTrack.
   */
  using GradientSampler = std::function<void(double x, double y, double *gradient_xy)>;

  class EventTrackManager {
  public:
    virtual ~EventTrackManager() = default;

    virtual void addTrack(int id, double t, double x, double y, double theta) = 0;

    virtual void removeTrack(int id) = 0;

    virtual void pushEvent(const Event &event, std::vector<TrackUpdate> &updates) = 0;

    /**
     * Optional: KLT template bootstrapping from frames (haste_bootstrap_from_frames: true). HasteTracker tracks the
     * seed with KLT to the next frame (position x, y at frame time t, flow direction flow_angle, flow magnitude
     * flow_magnitude) and asks the manager to initialize the track's template from the image gradient. Until then
     * the manager must not report updates for that track.
     */
    virtual bool supportsFrameBootstrap() const { return false; }

    virtual void bootstrapTrack(int id, double t, double x, double y, double flow_angle, double flow_magnitude,
                                const GradientSampler &gradient) {
      (void) id; (void) t; (void) x; (void) y; (void) flow_angle; (void) flow_magnitude; (void) gradient;
      throw std::logic_error(name() + " does not support haste_bootstrap_from_frames");
    }

    virtual std::string name() const { return "EventTrackManager"; }
  };

  using EventTrackManagerPtr = std::shared_ptr<EventTrackManager>;

}
