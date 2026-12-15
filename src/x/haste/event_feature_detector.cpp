//
// Factory for event-based feature detectors (fork extension, see README.md).
//

#include <x/haste/event_feature_detector.h>
#include <x/haste/efast_detector.h>

#include <stdexcept>

namespace x {
  EventFeatureDetectorPtr makeEventFeatureDetector(const Params &params) {
    if (params.haste_detector_type == "efast")
      return std::make_unique<EfastDetector>(params.img_width, params.img_height, params.haste_efast_window_s,
                                             params.haste_efast_min_score);
    throw std::runtime_error("Unknown haste_detector_type '" + params.haste_detector_type + "'");
  }
}
