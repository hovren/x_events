//
// The original HASTE trackers (Alzugaray & Chli, BMVC 2020) behind the x tracker interfaces (fork extension).
// Implemented in src/x/haste/haste_track_manager.cpp, the only translation unit that includes HASTE headers.
//
// Only available if libx was built with X_WITH_ORIGINAL_HASTE=ON (default). Consumers of the CMake target x::x
// get the compile definition X_WITH_ORIGINAL_HASTE=1 or 0 and can test it with #if X_WITH_ORIGINAL_HASTE.
//

#pragma once

#include <x/haste/event_patch_tracker.h>
#include <x/haste/event_track_manager.h>

namespace x {

  /**
   * The default tracker of HasteTracker: all tracks, each one an original HASTE tracker of type
   * params.haste_tracker_type. Supports haste_bootstrap_from_frames with the vendored HASTE.
   */
  EventTrackManagerPtr makeHasteTrackManager(const Params &params);

  /**
   * A single original HASTE tracker as a per-seed EventPatchTracker (has the signature of an
   * EventPatchTrackerFactory, e.g. for HasteTracker::setPatchTrackerFactory or for composing your own factory).
   */
  EventPatchTrackerPtr makeHastePatchTracker(double t, double x, double y, double theta, const Params &params);

  /**
   * "vendored" (include/x/haste/{core,tracking,types}) or "upstream" (X_HASTE_UPSTREAM_DIR).
   */
  const char *originalHasteSource();

}
