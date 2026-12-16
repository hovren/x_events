//
// Thin wrapper: the original HASTE trackers (Alzugaray & Chli, BMVC 2020) behind x::EventTrackManager and
// x::EventPatchTracker (fork extension). The HASTE code itself is not modified.
//
// This is the ONLY translation unit of libx that includes HASTE headers: they define non-inline functions, so a
// second including translation unit would cause multiple definitions. It is only compiled with
// X_WITH_ORIGINAL_HASTE=ON; without it libx contains no HASTE code and a tracker must be injected
// (HasteTracker::setTrackManager / setPatchTrackerFactory).
//
// Two HASTE sources are supported (CMake option X_ORIGINAL_HASTE_SOURCE):
//   vendored (default): the copy in include/x/haste/{core,tracking,types} that ships with x_events (JPL's
//            modified HASTE: Scalar = double, kTextureFactor = 0.1, initializeTrackerWithTemplate for KLT
//            bootstrapping). Reproduces the pre-interface results bit-identically.
//   upstream: an unmodified checkout of github.com/ialzugaray/haste (X_HASTE_UPSTREAM_DIR; tested with commit
//            955c80a). Scalar = float there, so timestamps are rebased to the first seed or event (see the note in
//            upstream include/haste/tracking/hypothesis_tracker.hpp, lines 21-26). No frame bootstrapping.
//

#include <x/haste/haste_track_manager.h>
#include <x/vio/types.h>

#if X_HASTE_UPSTREAM
#include <haste/tracking/correlation_tracker.hpp>
#include <haste/tracking/haste_correlation_tracker.hpp>
#include <haste/tracking/haste_correlation_star_tracker.hpp>
#include <haste/tracking/haste_difference_tracker.hpp>
#include <haste/tracking/haste_difference_star_tracker.hpp>
#else
#include <x/haste/tracking/correlation_tracker.hpp>
#include <x/haste/tracking/haste_correlation_tracker.hpp>
#include <x/haste/tracking/haste_correlation_star_tracker.hpp>
#include <x/haste/tracking/haste_difference_tracker.hpp>
#include <x/haste/tracking/haste_difference_star_tracker.hpp>
#endif

#include <cmath>
#include <map>
#include <memory>
#include <stdexcept>

namespace x {

  namespace {

    using HasteTracker_ = haste::HypothesisPatchTracker;
    using HasteTrackerPtr_ = std::shared_ptr<HasteTracker_>;
    using HasteTime = HasteTracker_::Time;
    using HasteLocation = HasteTracker_::Location;

#if X_HASTE_UPSTREAM
    // upstream HASTE: kTextureFactor = 0.2 (include/haste/tracking/hypothesis_tracker.hpp, line 38)
    static_assert(HasteTracker_::kEventWindowSize == 193, "unexpected upstream HASTE event window size");
    constexpr bool kRebaseTime = true;  // Scalar = float
#else
    // vendored HASTE: kTextureFactor = 0.1 (include/x/haste/tracking/hypothesis_tracker.hpp, lines 38-43)
    static_assert(HasteTracker_::kEventWindowSize == 97, "unexpected vendored HASTE event window size");
    constexpr bool kRebaseTime = false;  // Scalar = double: keep absolute timestamps (bit-identical to the stock code)
#endif

    // selects the HASTE variant (haste_tracker_type), as HasteTracker::createHypothesisTracker did upstream
    HasteTrackerPtr_ makeHaste(HasteTrackerType type, HasteTime t, HasteLocation x, HasteLocation y, double theta) {
      switch (type) {
        case HasteTrackerType::CORRELATION:
          return std::make_shared<haste::CorrelationTracker>(t, x, y, theta);
        case HasteTrackerType::HASTE_CORRELATION:
          return std::make_shared<haste::HasteCorrelationTracker>(t, x, y, theta);
        case HasteTrackerType::HASTE_CORRELATION_STAR:
          return std::make_shared<haste::HasteCorrelationStarTracker>(t, x, y, theta);
        case HasteTrackerType::HASTE_DIFFERENCE:
          return std::make_shared<haste::HasteDifferenceTracker>(t, x, y, theta);
        case HasteTrackerType::HASTE_DIFFERENCE_STAR:
        default:
          return std::make_shared<haste::HasteDifferenceStarTracker>(t, x, y, theta);
      }
    }

    // time rebasing for float HASTE builds; identity for the vendored (double) HASTE.
    // (A flag, not NaN, marks the unset origin: libx is compiled with -ffinite-math-only.)
    class TimeBase {
    public:
      HasteTime toHaste(double t) {
        if (kRebaseTime && !has_t0_) {
          t0_ = t;
          has_t0_ = true;
        }
        return static_cast<HasteTime>(kRebaseTime ? t - t0_ : t);
      }
      double fromHaste(HasteTime t) const { return kRebaseTime ? static_cast<double>(t) + t0_ : static_cast<double>(t); }
    private:
      double t0_ = 0.0;
      bool has_t0_ = false;
    };

    // ---------------------------------------------------------------------------------------------------------------
    // All tracks: one HASTE tracker per track, every event goes to every track (as in the stock per-patch loop).

    class HasteTrackManager : public EventTrackManager {
    public:
      explicit HasteTrackManager(const Params &params)
        : type_(params.haste_tracker_type), bootstrap_(params.haste_bootstrap_from_frames) {}

      void addTrack(int id, double t, double x, double y, double theta) override {
        tracks_[id] = Track{makeHaste(type_, time_.toHaste(t), x, y, theta), t, bootstrap_};
      }

      void removeTrack(int id) override { tracks_.erase(id); }

      void pushEvent(const Event &event, std::vector<TrackUpdate> &updates) override {
        const HasteTime et = time_.toHaste(event.ts);
        for (auto &[id, track] : tracks_) {
          if (track.ref_t > event.ts)  // reference-time guard, see event_track_manager.h
            continue;
          auto &h = *track.haste;
          const auto r = h.pushEvent(et, event.x, event.y);  // identical call to the stock HasteTracker::updatePatch
          if (track.awaiting_bootstrap)  // haste_bootstrap_from_frames: events accumulate, updates are not used yet
            continue;
          switch (r) {
            case HasteTracker_::kOutOfRange:
            case HasteTracker_::kInitializingEvent:
              break;
            case HasteTracker_::kRegularEvent:
              track.ref_t = time_.fromHaste(h.t());
              updates.push_back({id, TrackUpdateType::kRegular, track.ref_t, double(h.x()), double(h.y()),
                                 double(h.theta())});
              break;
            case HasteTracker_::kStateEvent:
            default:
              track.ref_t = time_.fromHaste(h.t());
              updates.push_back({id, TrackUpdateType::kState, track.ref_t, double(h.x()), double(h.y()),
                                 double(h.theta())});
              break;
          }
        }
      }

#if X_HASTE_UPSTREAM
      // upstream HASTE has no HypothesisPatchTracker::initializeTrackerWithTemplate: no KLT bootstrapping
      bool supportsFrameBootstrap() const override { return false; }
#else
      bool supportsFrameBootstrap() const override { return true; }

      // Same template construction as the stock HasteTracker::bootstrapFeatureKLT (moved here because it uses HASTE
      // internals): the template is the image log-gradient projected on the KLT flow direction.
      void bootstrapTrack(int id, double t, double x, double y, double flow_angle, double flow_magnitude,
                          const GradientSampler &gradient) override {
        auto it = tracks_.find(id);
        if (it == tracks_.end())
          return;
        Track &track = it->second;
        const auto &haste_tracker = track.haste;
        const auto &[et, ex, ey] = haste_tracker->event_window().middleEvent();
        (void) ex; (void) ey;
        haste::CorrelationTracker::Hypothesis bootstrapped_hypothesis{et, x, y, 0};

        HasteTracker_::Patch new_template;
        for (size_t py = 0; py < HasteTracker_::kPatchSize; ++py) {
          for (size_t px = 0; px < HasteTracker_::kPatchSize; ++px) {
            double x_p = x + static_cast<double>(px) - HasteTracker_::kPatchSizeHalf;
            double y_p = y + static_cast<double>(py) - HasteTracker_::kPatchSizeHalf;
            double g[2];
            gradient(x_p, y_p, g);
            new_template(py, px) = flow_magnitude * cos(flow_angle) * g[0] + flow_magnitude * sin(flow_angle) * g[1];
          }
        }
        new_template = ((new_template - new_template.minCoeff()) /
                        (new_template.maxCoeff() - new_template.minCoeff())).matrix();

        haste_tracker->initializeTrackerWithTemplate(new_template, bootstrapped_hypothesis);
        track.awaiting_bootstrap = false;
        track.ref_t = t;  // HasteTracker moved the patch to the frame time
      }
#endif

      std::string name() const override {
#if X_HASTE_UPSTREAM
        return "HasteTrackManager(upstream)";
#else
        return "HasteTrackManager(vendored)";
#endif
      }

    private:
      struct Track {
        HasteTrackerPtr_ haste;
        double ref_t;
        bool awaiting_bootstrap;
      };
      HasteTrackerType type_;
      bool bootstrap_;
      TimeBase time_;
      std::map<int, Track> tracks_;
    };

    // ---------------------------------------------------------------------------------------------------------------
    // One HASTE tracker as an EventPatchTracker (for PerPatchTrackManager / composition in user factories).

    class HastePatchTracker : public EventPatchTracker {
    public:
      HastePatchTracker(const Params &params, double t, double x, double y, double theta)
        : haste_(makeHaste(params.haste_tracker_type, time_.toHaste(t), x, y, theta)) {}

      Update pushEvent(const Event &event) override {
        switch (haste_->pushEvent(time_.toHaste(event.ts), event.x, event.y)) {
          case HasteTracker_::kOutOfRange:
            return Update::kOutOfRange;
          case HasteTracker_::kInitializingEvent:
            return Update::kInitializing;
          case HasteTracker_::kRegularEvent:
            return Update::kRegular;
          case HasteTracker_::kStateEvent:
          default:
            return Update::kState;
        }
      }
      double t() const override { return time_.fromHaste(haste_->t()); }
      double x() const override { return haste_->x(); }
      double y() const override { return haste_->y(); }
      double theta() const override { return haste_->theta(); }

    private:
      TimeBase time_;  // declared before haste_: initialized first
      HasteTrackerPtr_ haste_;
    };

  }  // namespace

  EventTrackManagerPtr makeHasteTrackManager(const Params &params) {
    return std::make_shared<HasteTrackManager>(params);
  }

  EventPatchTrackerPtr makeHastePatchTracker(double t, double x, double y, double theta, const Params &params) {
    return std::make_shared<HastePatchTracker>(params, t, x, y, theta);
  }

  const char *originalHasteSource() {
#if X_HASTE_UPSTREAM
    return "upstream";
#else
    return "vendored";
#endif
  }

}
