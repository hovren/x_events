//
// Created by Florian Mahlknecht on 2021-07-05.
// Copyright (c) 2021 NASA / JPL. All rights reserved.

#pragma once

#include <x/eklt/async_patch.h>
#include <vector>
#include <x/common/event_types.h>
#include <x/vision/types.h>
#include <x/vision/camera.h>
#include <x/eklt/async_feature_interpolator.h>


namespace x {

  class AsyncFeatureTracker {
  public:

    explicit AsyncFeatureTracker(Camera camera, AsyncFrontendParams async_frontend_params, EventsPerformanceLoggerPtr event_perf_logger = nullptr);

    virtual bool updatePatch(AsyncPatch &patch, const Event &event) = 0;

    virtual void onInit(const ImageBuffer::iterator &image_it) = 0;

    virtual std::vector<AsyncPatch *> getActivePatches() = 0;
    virtual void discardPatch(AsyncPatch &async_patch) = 0;

    virtual ~AsyncFeatureTracker() = default;

    virtual void onNewImageReceived() {};

    virtual void onPostEvent() {};

    /**
     * Fork extension: called for every event at the top of the per-event loop in processEvents(), before the event
     * is passed to the patches. Used by HasteTracker to buffer the detection window and to feed event detectors.
     */
    virtual void onEvent(const Event &event) { (void) event; };

    /**
     * Fork extension: update the patches with one event, called once per event in processEvents(); returns true if
     * some patch changed. The default passes the event to updatePatch() for every active patch (upstream behaviour);
     * HasteTracker overrides it to drive its multi-track EventTrackManager.
     */
    virtual bool updatePatches(const Event &event) {
      bool changed = false;
      for (AsyncPatch* patch: getActivePatches())
        changed |= updatePatch(*patch, event);
      return changed;
    }

    /**
     * Fork extension: frame-free mode. If enabled, processEvents() does not wait for a first image, onInit() is never
     * called and images passed to processImage() are only kept (latest one) for visualization.
     * @param width,height image size, used to return a blank image from getCurrentImage() when no image is present
     * @param n_tiles_h,n_tiles_w,max_feat_per_tile tiling of that blank image (as Params::n_tiles_h, ...). The tiling
     *        must be set: TrackManager::manageTracks calls TiledImage::setTileForFeature on it, which loops forever
     *        for a zero tile size.
     */
    void setFrameFree(bool frame_free, int width, int height, int n_tiles_h = 1, int n_tiles_w = 1,
                      int max_feat_per_tile = 1) {
      frame_free_ = frame_free;
      img_width_ = width;
      img_height_ = height;
      n_tiles_h_ = n_tiles_h;
      n_tiles_w_ = n_tiles_w;
      max_feat_per_tile_ = max_feat_per_tile;
    }

    void setAsyncFrontendParams(const AsyncFrontendParams& async_frontend_params);

    void setCamera(const Camera &camera) {
      interpolator_.setCamera(camera);
    }

    /**
     * @brief processes all events in array and returns a list of match lists, able to generate an EKF update
     */
    std::vector<MatchList> processEvents(const EventArray::ConstPtr &msg);

    /**
     * Processes new image. Timestamp is passed instead of using current_img.getTimestamp() to allow for corrections.
     * @param timestamp corrected timestamp
     * @param current_img APS frame
     */
    void processImage(double timestamp, const TiledImage &current_img);

    void extractFeatures(std::vector<cv::Point2d> &features, int num_patches,
                         const ImageBuffer::iterator &image_it, int patch_size);

    TiledImage getCurrentImage() {
      if (images_.empty() || !got_first_image_)  // frame-free mode without images: blank image with valid tiling
        return TiledImage(cv::Mat::zeros(img_height_, img_width_, CV_8UC1), most_current_time_, 0,
                          static_cast<unsigned>(n_tiles_h_), static_cast<unsigned>(n_tiles_w_),
                          static_cast<unsigned>(max_feat_per_tile_));
      return current_image_it_->second;
    }

  protected:
    // pointers to most recent image and time
    ImageBuffer::iterator current_image_it_;

    // image flags
    bool got_first_image_;
    ImageBuffer images_;
    AsyncFeatureInterpolator interpolator_;
    double most_current_time_;
    AsyncFrontendParams params_;
    EventsPerformanceLoggerPtr event_perf_logger_;

    // fork extension: frame-free mode, see setFrameFree()
    bool frame_free_ = false;
    int img_width_ = 0;
    int img_height_ = 0;
    int n_tiles_h_ = 1;
    int n_tiles_w_ = 1;
    int max_feat_per_tile_ = 1;


  private:
    /**
     * @brief Always assigns image to the first image before time  t_start
     */
    inline bool updateFirstImageBeforeTime(double t_start, ImageBuffer::iterator &current_image_it) {
      bool next_image = false;
      auto next_image_it = current_image_it;

      while (next_image_it->first < t_start) {
        ++next_image_it;
        if (next_image_it == images_.end())
          break;

        if (next_image_it->first < t_start) {
          next_image = true;
          current_image_it = next_image_it;
        }
      }

      return next_image;
    }

    int events_till_next_ekf_update_ = -1;
    double last_ekf_update_timestamp_ = -1;
  };

}


