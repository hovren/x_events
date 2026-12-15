//
// Adapter: the vendored HASTE trackers (include/x/haste/tracking/) behind the EventPatchTracker interface
// (implemented at the end of src/x/haste/haste_tracker.cpp, the only translation unit including the HASTE headers)
// (fork extension). This is the default per-patch tracker of HasteTracker.
//

#pragma once

#include <x/haste/event_patch_tracker.h>
#include <x/haste/types.h>   // forward declaration of haste::HypothesisPatchTracker, x::HypothesisTrackerPtr

namespace x {

  class HasteEventPatchTracker : public EventPatchTracker {
  public:
    explicit HasteEventPatchTracker(HypothesisTrackerPtr haste_tracker) : haste_(std::move(haste_tracker)) {}

    Update pushEvent(const Event &event) override;
    double t() const override;
    double x() const override;
    double y() const override;
    double theta() const override;

    /**
     * Access to the wrapped HASTE tracker (used for KLT bootstrapping from frames).
     */
    const HypothesisTrackerPtr &haste() const { return haste_; }

  private:
    HypothesisTrackerPtr haste_;
  };

  /**
   * The default per-patch tracker: the vendored HASTE variant selected by params.haste_tracker_type, wrapped in a
   * HasteEventPatchTracker. Has the signature of an EventPatchTrackerFactory, so it can be wrapped or composed by user
   * factories without including the HASTE headers.
   */
  EventPatchTrackerPtr makeHastePatchTracker(double t, double x, double y, double theta, const Params &params);

}
