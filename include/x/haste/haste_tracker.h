//
// Created by Florian Mahlknecht on 2021-07-05.
// Copyright (c) 2021 NASA / JPL. All rights reserved.


#pragma once

#include <x/common/event_types.h>
#include <x/vision/types.h>
#include <x/vision/camera.h>
#include <x/eklt/async_feature_tracker.h>
#include <x/haste/haste_patch.h>
#include <x/haste/event_feature_detector.h>
#include <x/haste/event_patch_tracker.h>
#include <x/haste/event_track_manager.h>

#include <deque>
#include <queue>
#include <unordered_map>
#include <limits>


namespace x {

  class HasteTracker : public AsyncFeatureTracker {
  public:
    explicit HasteTracker(Camera camera, Params params = {},
                         EventsPerformanceLoggerPtr event_perf_logger = nullptr);

    std::vector<AsyncPatch *> getActivePatches() override {
      std::vector<AsyncPatch *> ret;
      ret.reserve(patches_.size()); // prepare for best case
      for (auto &p : patches_)
        if (!p.lost_)
          ret.push_back(&p);
      return ret;
    }

//    void renderVisualization(TiledImage &tracker_debug_image_output);

    /**
     * @brief Initializes a viewer and optimizer with the first image. Also extracts first features.
     * @param image_it CV_8U gray-scale image on which features are extracted.
     */
    void onInit(const ImageBuffer::iterator &image_it) override;

    void onNewImageReceived() override;


    /**
     * Not used: HasteTracker processes each event once for all patches in updatePatches() (fork extension).
     */
    bool updatePatch(AsyncPatch &patch, const Event &event) override;

    /**
     * Fork extension: passes the event once to the EventTrackManager and applies the reported track updates.
     */
    bool updatePatches(const Event &event) override;

    void setParams(const Params &params);

    /**
     * Fork extension (event-based detection): buffers the detection window and feeds the event detector.
     */
    void onEvent(const Event &event) override;

    /**
     * Fork extension (event-based detection): refill trigger, runs the detector after the event has been processed.
     */
    void onPostEvent() override;

    /**
     * Fork extension: replace the detector (e.g. with your own implementation) after setParams().
     */
    void setEventFeatureDetector(EventFeatureDetectorPtr detector) {
      detector_ = std::move(detector);
      detector_injected_ = static_cast<bool>(detector_);
    }

    /**
     * Fork extension: replace the tracker. Call after setParams() (HASTEVIO::setUp) and before the first event or
     * image; pass nullptr to restore the default (the original HASTE, x::makeHasteTrackManager, if libx was built
     * with X_WITH_ORIGINAL_HASTE=ON). See include/x/haste/event_track_manager.h for the contract.
     */
    void setTrackManager(EventTrackManagerPtr manager);

    /**
     * Fork extension: per-seed tracker objects instead of a multi-track manager: installs a PerPatchTrackManager
     * (include/x/haste/per_patch_track_manager.h) around the factory. An empty function restores the default.
     */
    void setPatchTrackerFactory(EventPatchTrackerFactory factory);

    /**
     * The tracker in use (nullptr until the first track if the default is used).
     */
    const EventTrackManagerPtr &getTrackManager() const { return track_manager_; }

    ~HasteTracker() override;

  private:

    /**
     * @brief checks all features if they can be bootstrapped
     */
    void bootstrapAllPossiblePatches(HastePatches &patches, const ImageBuffer::iterator &image_it);

    /**
   * @brief bootstrapping features: Uses first two frames to initialize feature translation and optical flow.
   */
    void bootstrapFeatureKLT(HastePatch &patch, const cv::Mat &last_image, const TiledImage &current_image, Interpolator* interpolator);

    /**
     * Fork extension: creates the default tracker if none was injected, checks frame-bootstrapping support.
     */
    EventTrackManager &trackManager();

    /**
     * Fork extension: starts the track of patches_[slot] (seeded by reset()) in the EventTrackManager.
     */
    void startTrack(int slot);

    /**
     * Fork extension: stops the track of a patch in the EventTrackManager (idempotent).
     */
    void stopTrack(const HastePatch &patch);

    /**
     * Fork extension: applies one TrackUpdate to its patch (formerly the body of updatePatch); true if the patch
     * changed.
     */
    bool applyUpdate(HastePatch &patch, const TrackUpdate &update);

    /**
     * @brief add new features
     */
    void addFeatures(std::vector<int> &lost_indices, const ImageBuffer::iterator &image_it);

    /**
     * @brief reset patches that have been lost.
     */
    void resetPatches(HastePatches &new_patches, std::vector<int> &lost_indices, const ImageBuffer::iterator &image_it);

    /**
     * @brief initialize corners on an image
     */
    void initPatches(HastePatches &patches, std::vector<int> &lost_indices, const int &corners,
                     const ImageBuffer::iterator &image_it);

    inline void padBorders(const cv::Mat &in, cv::Mat &out, int p) {
      out = cv::Mat(in.rows + p * 2, in.cols + p * 2, in.depth());
      cv::Mat gray(out, cv::Rect(p, p, in.cols, in.rows));
      copyMakeBorder(in, out, p, p, p, p, cv::BORDER_CONSTANT);
    }


    /**
     * @brief checks if the optimization cost is above 1.6 (as described in the paper)
     */
    inline bool shouldDiscard(HastePatch &patch) {
      bool out_of_fov = isPointOutOfView(patch.getCenter());
//      bool exceeded_error = patch.tracking_quality_ < params_.eklt_tracking_quality;

      return out_of_fov;
    }

    inline bool isPointOutOfView(const cv::Point2d &p) const {
      return (p.y < 0 || p.y >= params_.img_height || p.x < 0 || p.x >= params_.img_width);
    }

    /**
     * Fork extension: true if new features are needed (stock rule + optional running-patch rule)
     */
    bool needsNewFeatures() const;

    /**
     * Fork extension: run the event detector on the current window and seed lost slots with the result.
     */
    void detectAndSeedFeatures(double t_end);

    void logFeatureEvent(const std::string &type, const HastePatch &patch, double t, double dt);

    Params params_;

    // fork extension: event-based detection state
    EventFeatureDetectorPtr detector_;
    bool detector_injected_ = false;
    // fork extension: multi-track tracker state
    EventTrackManagerPtr track_manager_;
    bool track_manager_injected_ = false;
    std::unordered_map<int, int> track_slot_;  // track (patch) id -> index in patches_
    std::vector<TrackUpdate> updates_;          // reused per event
    std::vector<std::pair<int, int>> actions_;  // (slot, index in updates_ or -1 for an init timeout), per event
    std::vector<int> timed_out_;                // slots, per event
    // pending init timeouts: (seed time, track id), earliest first
    std::priority_queue<std::pair<double, int>, std::vector<std::pair<double, int>>,
                        std::greater<std::pair<double, int>>> init_deadlines_;
    std::deque<Event> det_window_;
    double first_event_t_ = -1.0;
    double last_detection_t_ = 0.0;
    bool has_detection_ = false;  // a flag, not -inf: libx is compiled with -ffinite-math-only
    struct {
      long detections = 0, seeded = 0, initialized = 0, timeouts = 0, lost_running = 0;
      double sum_init_latency = 0.0;
    } det_stats_;

    // patch parameters
    HastePatches patches_;
    std::vector<int> lost_indices_;

    void discardPatch(AsyncPatch& async_patch) override;

  };

}
