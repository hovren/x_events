//
// Event-based feature detector interface for the HASTE frontend (fork extension, see README.md).
//
// The HASTE frontend buffers the most recent `haste_det_window_s` seconds of events (default 50 ms) and, when new
// features are needed, hands that window to an EventFeatureDetector. The detector returns seed positions and seed
// timestamps. HASTE then builds its template itself from the events *after* the seed timestamp ("non-centred",
// future-only initialization: the seed timestamp is the reference time of the new HypothesisPatchTracker, and it
// initializes after kEventWindowSize = 97 in-patch events (= 1 + 2*floor(kTextureFactor*31*31/2), kTextureFactor = 0.1,
// x/haste/tracking/hypothesis_tracker.hpp lines 38-43 of the vendored copy; upstream HASTE uses 0.2 -> 193, see
// github.com/ialzugaray/haste 955c80a include/haste/tracking/hypothesis_tracker.hpp line 38), see
// HypothesisPatchTracker::pushEvent / initializeTracker in x/haste/tracking/hypothesis_tracker_impl.hpp).
//
// To plug in your own detector: derive from EventFeatureDetector, implement detect(), and add it to
// makeEventFeatureDetector() in src/x/haste/event_feature_detector.cpp.

#pragma once

#include <deque>
#include <memory>
#include <string>
#include <vector>

#include <opencv2/core/core.hpp>
#include <x/common/event_types.h>
#include <x/vio/types.h>

namespace x {

  struct DetectedFeature {
    cv::Point2d pt;     // seed position in (distorted) pixel coordinates, same frame as the events
    double t;           // seed timestamp [s]: HASTE starts accumulating its template from events with ts >= t
    double score = 0.0; // detector-specific, only used for logging / ordering
  };

  class EventFeatureDetector {
  public:
    virtual ~EventFeatureDetector() = default;

    /**
     * Called for every incoming event, before the event is passed to the trackers. Detectors that keep internal
     * state (e.g. a Surface of Active Events) can update it here. Window-based detectors can ignore it.
     */
    virtual void addEvent(const Event &e) { (void) e; }

    /**
     * Detect up to max_n new features.
     * @param window        events of the detection window, oldest first, spanning [t_end - haste_det_window_s, t_end]
     * @param t_end         timestamp of the last event of the window
     * @param active        centers of all patches currently in use (tracking or still initializing); new features
     *                      should keep at least min_distance pixels from them
     * @param max_n         maximum number of features to return
     * @param min_distance  minimum distance to active features and among new features [px]
     * @param border        minimum distance to the image border [px] (HASTE patch half size)
     */
    virtual std::vector<DetectedFeature> detect(const std::deque<Event> &window, double t_end,
                                                const std::vector<cv::Point2d> &active, int max_n,
                                                int min_distance, int border) = 0;
  };

  using EventFeatureDetectorPtr = std::unique_ptr<EventFeatureDetector>;

  /**
   * Factory: creates the detector selected by params.haste_detector_type ("efast").
   */
  EventFeatureDetectorPtr makeEventFeatureDetector(const Params &params);

}
