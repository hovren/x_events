//
// Adapter: per-seed tracker objects (x::EventPatchTracker) behind the multi-track EventTrackManager interface
// (fork extension). HasteTracker::setPatchTrackerFactory(factory) installs one of these.
//
// Every event is passed to every active tracker, like the per-patch loop of the stock HasteTracker
// (AsyncFeatureTracker::processEvents + HasteTracker::updatePatch before the multi-track interface).
//

#pragma once

#include <map>
#include <stdexcept>
#include <utility>

#include <x/haste/event_patch_tracker.h>
#include <x/haste/event_track_manager.h>
#include <x/vio/types.h>

namespace x {

  class PerPatchTrackManager : public EventTrackManager {
  public:
    PerPatchTrackManager(EventPatchTrackerFactory factory, Params params)
      : factory_(std::move(factory)), params_(std::move(params)) {}

    void addTrack(int id, double t, double x, double y, double theta) override {
      auto tracker = factory_(t, x, y, theta, params_);
      if (!tracker)
        throw std::runtime_error("patch tracker factory returned nullptr");
      tracks_[id] = Track{std::move(tracker), t};
    }

    void removeTrack(int id) override { tracks_.erase(id); }

    void pushEvent(const Event &event, std::vector<TrackUpdate> &updates) override {
      for (auto &[id, track] : tracks_) {
        if (track.ref_t > event.ts)  // reference-time guard, see event_track_manager.h
          continue;
        auto &tr = *track.tracker;
        switch (tr.pushEvent(event)) {
          case EventPatchTracker::Update::kOutOfRange:
          case EventPatchTracker::Update::kInitializing:
            break;
          case EventPatchTracker::Update::kRegular:
            track.ref_t = tr.t();
            updates.push_back({id, TrackUpdateType::kRegular, tr.t(), tr.x(), tr.y(), tr.theta()});
            break;
          case EventPatchTracker::Update::kState:
            track.ref_t = tr.t();
            updates.push_back({id, TrackUpdateType::kState, tr.t(), tr.x(), tr.y(), tr.theta()});
            break;
        }
      }
    }

    std::string name() const override { return "PerPatchTrackManager"; }

  private:
    struct Track {
      EventPatchTrackerPtr tracker;
      double ref_t;
    };
    EventPatchTrackerFactory factory_;
    Params params_;
    std::map<int, Track> tracks_;
  };

}
