//
// Created by Florian Mahlknecht on 2021-07-05.
// Copyright (c) 2021 NASA / JPL. All rights reserved.

#include <x/haste/haste_tracker.h>
#include <x/vision/camera.h>
#include <x/vision/utils.h>

#include <opencv2/core/core.hpp>
#include <opencv2/video/tracking.hpp>

#include <easy/profiler.h>
#include <x/eklt/utils.h>
#include <x/haste/per_patch_track_manager.h>
#if X_WITH_ORIGINAL_HASTE
#include <x/haste/haste_track_manager.h>  // declarations only; the HASTE code is in haste_track_manager.cpp
#endif

#include <algorithm>
#include <chrono>
#include <stdexcept>
#include <iomanip>
#include <iostream>

using namespace x;

HasteTracker::HasteTracker(Camera camera, Params params, EventsPerformanceLoggerPtr event_perf_logger)
  : AsyncFeatureTracker(std::move(camera), params.haste_async_frontend_params, std::move(event_perf_logger))
  , params_(std::move(params)) {}

void HasteTracker::setParams(const Params &params) {
  params_ = params;
  setAsyncFrontendParams(params.haste_async_frontend_params);

  // fork extension: event-based detection implies frame-free mode
  setFrameFree(params.haste_event_detection, params.img_width, params.img_height, params.n_tiles_h, params.n_tiles_w,
               params.max_feat_per_tile);
  if (params.haste_event_detection && !detector_injected_)  // keep a detector injected by the user
    detector_ = makeEventFeatureDetector(params);
  if (!track_manager_injected_)  // the default tracker is (re)created with these params on the first track
    track_manager_.reset();
}

void HasteTracker::setTrackManager(EventTrackManagerPtr manager) {
  if (!track_slot_.empty())
    throw std::logic_error("HasteTracker::setTrackManager: tracks already started; call it after setUp() and "
                           "before processing events or images");
  track_manager_ = std::move(manager);
  track_manager_injected_ = static_cast<bool>(track_manager_);
}

void HasteTracker::setPatchTrackerFactory(EventPatchTrackerFactory factory) {
  setTrackManager(factory ? std::make_shared<PerPatchTrackManager>(std::move(factory), params_) : nullptr);
}

EventTrackManager &HasteTracker::trackManager() {
  if (!track_manager_) {
#if X_WITH_ORIGINAL_HASTE
    track_manager_ = makeHasteTrackManager(params_);
#else
    throw std::runtime_error("HasteTracker: libx was built without the original HASTE (X_WITH_ORIGINAL_HASTE=OFF); "
                             "install a tracker with HasteTracker::setTrackManager or setPatchTrackerFactory after "
                             "setUp()");
#endif
    if (params_.haste_bootstrap_from_frames && !track_manager_->supportsFrameBootstrap())
      throw std::runtime_error("haste_bootstrap_from_frames is not supported by " + track_manager_->name());
  }
  return *track_manager_;
}

void HasteTracker::startTrack(int slot) {
  HastePatch &patch = patches_[slot];
  auto &manager = trackManager();
  if (params_.haste_bootstrap_from_frames && !manager.supportsFrameBootstrap())
    throw std::runtime_error("haste_bootstrap_from_frames is not supported by " + manager.name());
  track_slot_[patch.getId()] = slot;
  manager.addTrack(patch.getId(), patch.t_init_, patch.init_center_.x, patch.init_center_.y, 0);
  if (params_.haste_init_timeout_s > 0 && !params_.haste_bootstrap_from_frames)
    init_deadlines_.emplace(patch.t_init_, patch.getId());
}

void HasteTracker::stopTrack(const HastePatch &patch) {
  if (track_slot_.erase(patch.getId()) > 0 && track_manager_)
    track_manager_->removeTrack(patch.getId());
}

HasteTracker::~HasteTracker() {
  if (det_stats_.detections > 0 || det_stats_.initialized > 0) {
    std::cout << "[HASTE] detections: " << det_stats_.detections
              << ", seeded: " << det_stats_.seeded
              << ", HASTE-initialized: " << det_stats_.initialized
              << ", mean seed->init latency: "
              << (det_stats_.initialized > 0 ? 1e3 * det_stats_.sum_init_latency / det_stats_.initialized : 0.0)
              << " ms, init timeouts: " << det_stats_.timeouts
              << ", lost after init: " << det_stats_.lost_running << std::endl;
  }
}

void HasteTracker::logFeatureEvent(const std::string &type, const HastePatch &patch, double t, double dt) {
  if (event_perf_logger_)
    event_perf_logger_->haste_feature_events_csv.addRow(type, patch.getId(), t, patch.t_init_,
                                                        patch.getCenter().x, patch.getCenter().y, dt);
}

void HasteTracker::onEvent(const Event &event) {
  if (!params_.haste_event_detection)
    return;

  if (patches_.empty()) {
    // create the (fixed size) slot pool on the first event; all slots start lost and are filled by the detector.
    // patches_ must never be resized afterwards, as discardPatch() stores indices computed from addresses.
    patches_.reserve(params_.haste_max_corners);
    for (int i = 0; i < params_.haste_max_corners; i++) {
      patches_.emplace_back(params_, event_perf_logger_);
      lost_indices_.push_back(i);
    }
    first_event_t_ = event.ts;
  }

  // detection window: events of the last haste_det_window_s seconds
  det_window_.push_back(event);
  while (!det_window_.empty() && det_window_.front().ts < event.ts - params_.haste_det_window_s)
    det_window_.pop_front();

  if (detector_)
    detector_->addEvent(event);
}

bool HasteTracker::needsNewFeatures() const {
  // stock refill rule, as in onNewImageReceived()
  if (lost_indices_.size() > static_cast<size_t>(params_.haste_max_corners - params_.haste_min_corners))
    return true;

  // optional: count patches with a running HASTE state (seeded but still initializing ones do not count)
  if (params_.haste_det_min_running > 0) {
    int running = 0;
    for (const auto &p : patches_)
      if (!p.lost_ && p.haste_running_)
        ++running;
    if (running < params_.haste_det_min_running)
      return true;
  }
  return false;
}

void HasteTracker::onPostEvent() {
  if (!params_.haste_event_detection || det_window_.empty() || !detector_)
    return;

  const double t = det_window_.back().ts;

  // cheap checks first: full window available, rate limit, enough events, free slots
  if (t - first_event_t_ < params_.haste_det_window_s)
    return;
  if (has_detection_ && t - last_detection_t_ < params_.haste_det_min_interval_s)
    return;
  if (static_cast<int>(det_window_.size()) < params_.haste_det_min_events)
    return;
  if (lost_indices_.empty() || !needsNewFeatures())
    return;

  detectAndSeedFeatures(t);
}

void HasteTracker::detectAndSeedFeatures(double t_end) {
  const auto wall_start = std::chrono::steady_clock::now();

  std::vector<cv::Point2d> active;
  for (AsyncPatch *p : getActivePatches())
    active.push_back(p->getCenter());

  const int max_n = static_cast<int>(lost_indices_.size());
  const int border = (params_.haste_patch_size - 1) / 2;
  auto features = detector_->detect(det_window_, t_end, active, max_n,
                                    params_.haste_async_frontend_params.detection_min_distance, border);

  int n_seeded = 0;
  for (const auto &f : features) {
    if (lost_indices_.empty())
      break;
    const int index = lost_indices_.back();
    lost_indices_.pop_back();

    // non-centred initialization: the HypothesisPatchTracker starts at the seed time and builds its template from
    // the next kEventWindowSize in-patch events with ts >= f.t
    HastePatch &patch = patches_[index];
    patch.reset(f.pt, f.t);
    startTrack(index);
    logFeatureEvent("seed", patch, f.t, 0.0);
    ++n_seeded;
  }

  last_detection_t_ = t_end;
  has_detection_ = true;
  ++det_stats_.detections;
  det_stats_.seeded += n_seeded;

  const double wall_ms =
    std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - wall_start).count();
  if (event_perf_logger_)
    event_perf_logger_->haste_detections_csv.addRow(t_end, static_cast<int>(det_window_.size()), max_n,
                                                    static_cast<int>(features.size()), wall_ms);
}

void HasteTracker::initPatches(HastePatches &patches, std::vector<int> &lost_indices, const int &corners,
                              const ImageBuffer::iterator &image_it) {

  std::vector<cv::Point2d> features;
  // extract Harris corners
  extractFeatures(features, corners, image_it, params_.haste_patch_size);

  for (const auto & feature : features) {
    patches.emplace_back(feature, image_it->first, params_, event_perf_logger_);
  }

  // fill up patches to full capacity and set all of the filled patches to lost
  for (int i = patches.size(); i < corners; i++) {
    patches.emplace_back(params_, event_perf_logger_);
    lost_indices.push_back(i);
  }

//  // extract log image gradient patches that act as features and are used to
//  // compute the adaptive batchSize as per equation 15
//  const int &p = (params_.eklt_patch_size - 1) / 2;
//  cv::Mat I_x, I_y, I_x_padded, I_y_padded;
//  optimizer_.getLogGradients(image_it->second, I_x, I_y);
//
//  padBorders(I_x, I_x_padded, p);
//  padBorders(I_y, I_y_padded, p);
//
//  for (size_t i = 0; i < patches.size(); i++) {
//    HastePatch &patch = patches[i];
//    if (patch.lost_) {
//      patch.gradient_xy_ = std::make_pair(cv::Mat::zeros(2 * p + 1, 2 * p + 1, CV_64F),
//                                          cv::Mat::zeros(2 * p + 1, 2 * p + 1, CV_64F));
//    } else {
//      const int x_min = patch.getCenter().x;
//      const int y_min = patch.getCenter().y;
//
//      patch.gradient_xy_ = std::make_pair(
//        I_x_padded.rowRange(y_min, y_min + 2 * p + 1).colRange(x_min, x_min + 2 * p + 1).clone(),
//        I_y_padded.rowRange(y_min, y_min + 2 * p + 1).colRange(x_min, x_min + 2 * p + 1).clone());
//
//      // sets adaptive batch size based on gradients according to equation (15) in the paper
//      setBatchSize(patch, params_.eklt_displacement_px);
//    }
//  }
}

void HasteTracker::onInit(const ImageBuffer::iterator &image_it) {
  // extracts corners and extracts patches around them.
  initPatches(patches_, lost_indices_, params_.haste_max_corners, image_it);
  // fork extension: start the tracks of the seeded patches
  for (size_t i = 0; i < patches_.size(); i++)
    if (!patches_[i].lost_)
      startTrack(static_cast<int>(i));

//  // initializes the image gradients in x and y directions for the first image
//  // and initializes the ceres cubic interpolator for use in the optimizer
//  optimizer_.precomputeLogImageArray(patches_, image_it);
//
//  // init the data arrays that are used by the viewer
//  // the time stamp drawn on the viewer is zeroed at image_it->first
//  if (params_.eklt_display_features)
//    viewer_ptr_->initViewData(image_it->first);
}

bool HasteTracker::updatePatch(AsyncPatch &async_patch, const Event &event) {
  (void) async_patch; (void) event;
  throw std::logic_error("HasteTracker::updatePatch is not used, see HasteTracker::updatePatches");
}

bool HasteTracker::updatePatches(const Event &event) {
  // Fork extension. Equivalent to the upstream per-patch loop (AsyncFeatureTracker::updatePatches calling
  // updatePatch for every active patch in slot order), with the tracking moved into one EventTrackManager:
  //   1. init timeouts (formerly checked per patch before passing it the event),
  //   2. one call to the tracker for all tracks,
  //   3. the timeouts and updates applied in slot order, so that discarded slots end up in lost_indices_ in the same
  //      order as before (this decides which slot the next seed gets, and thereby the order of the EKF matches).
  if (track_slot_.empty() && init_deadlines_.empty())
    return false;

  timed_out_.clear();
  while (!init_deadlines_.empty() && event.ts - init_deadlines_.top().first > params_.haste_init_timeout_s) {
    const int id = init_deadlines_.top().second;
    init_deadlines_.pop();
    auto it = track_slot_.find(id);
    if (it == track_slot_.end())
      continue;  // already discarded
    const HastePatch &patch = patches_[it->second];
    if (patch.lost_ || patch.haste_running_ || patch.getCurrentTime() > event.ts)
      continue;
    timed_out_.push_back(it->second);
    track_manager_->removeTrack(id);  // must not see this event any more (the slot is discarded below)
  }

  updates_.clear();
  trackManager().pushEvent(event, updates_);
  if (updates_.empty() && timed_out_.empty())
    return false;

  actions_.clear();
  for (int slot : timed_out_)
    actions_.emplace_back(slot, -1);
  for (size_t i = 0; i < updates_.size(); i++) {
    auto it = track_slot_.find(updates_[i].id);
    if (it != track_slot_.end())
      actions_.emplace_back(it->second, static_cast<int>(i));
  }
  std::stable_sort(actions_.begin(), actions_.end(),
                   [](const auto &a, const auto &b) { return a.first < b.first; });

  bool changed = false;
  for (const auto &[slot, i] : actions_) {
    HastePatch &patch = patches_[slot];
    if (patch.lost_ || patch.getCurrentTime() > event.ts)  // as in the upstream updatePatch
      continue;
    if (i < 0) {
      // fork extension: discard seeds that the tracker could not initialize in time (e.g. too few events in the patch)
      ++det_stats_.timeouts;
      logFeatureEvent("timeout", patch, event.ts, event.ts - patch.t_init_);
      discardPatch(patch);
      continue;
    }
    // events accumulate in the tracker, but updates are only used after KLT bootstrapping
    if (params_.haste_bootstrap_from_frames && !patch.initialized_)
      continue;
    changed |= applyUpdate(patch, updates_[i]);
  }
  return changed;
}

bool HasteTracker::applyUpdate(HastePatch &patch, const TrackUpdate &update) {
  switch (update.type) {
    case TrackUpdateType::kLost:
      discardPatch(patch);
      return false;
    case TrackUpdateType::kRegular:
      // confirm last position
      patch.confirmLastPosition(update.t);
      break;
    case TrackUpdateType::kState: {
      const double t_state = update.t;
      const cv::Point2d c_state{update.x, update.y};

      if (!patch.haste_running_) {
        // first state: the tracker has just built its template (HASTE: at the time of the middle event of its event
        // window)
        patch.haste_running_ = true;
        patch.t_haste_init_ = t_state;
        ++det_stats_.initialized;
        det_stats_.sum_init_latency += t_state - patch.t_init_;
        logFeatureEvent("init", patch, t_state, t_state - patch.t_init_);

        if (params_.haste_fix_init_track && !params_.haste_bootstrap_from_frames) {
          // Fix A: start the track at the tracker initialization instead of appending to the seed point. Otherwise
          // (t_seed, seed) -> (t_state, seed) is a stationary segment, which the interpolator turns into a zero-flow
          // feature measurement, although nothing is known about the motion between t_seed and t_state.
          patch.resetTrack(t_state, c_state);
          break;
        }
      }
      patch.updateCenter(t_state, c_state);
      break;
    }
  }

  if (shouldDiscard(patch)) {
    discardPatch(patch);
  }

  // if we arrived here, the patch has been updated
  return true;
}

void HasteTracker::addFeatures(std::vector<int> &lost_indices, const ImageBuffer::iterator &image_it) {
  // find new patches to replace them lost features
  std::vector<cv::Point2d> features;

  extractFeatures(features, lost_indices.size(), image_it, params_.haste_patch_size);

  if (!features.empty()) {
    HastePatches patches;

    for (const auto & feature : features) {
      patches.emplace_back(feature, image_it->first, params_, event_perf_logger_);
    }

//    // pass the new image to the optimizer to use for future optimizations
//    optimizer_.precomputeLogImageArray(patches, image_it);

    // reset all lost features with newly initialized ones
    resetPatches(patches, lost_indices, image_it);
  }
}

void HasteTracker::bootstrapAllPossiblePatches(HastePatches &patches, const ImageBuffer::iterator &image_it) {
  std::vector<double> grad;
  Grid* grid = nullptr;
  Interpolator* interpolator = nullptr;

  for (auto & patch : patches) {
    // if a patch is already bootstrapped, lost or has just been extracted
    if (patch.initialized_ || patch.lost_ || patch.t_init_ == image_it->first)
      continue;

    // compute gradients only if necessary
    if (!interpolator) {
      cv::Mat I_x, I_y;
      computeLogImgGradients(image_it->second, I_x, I_y, 1e-2, true);

      // initialize grid that is used by ceres interpolator
      for (int row = 0; row < image_it->second.rows; row++) {
        for (int col = 0; col < image_it->second.cols; col++) {
          grad.push_back(I_x.at<double>(row, col));
          grad.push_back(I_y.at<double>(row, col));
        }
      }
      grid = new Grid(grad.data(), 0, image_it->second.rows, 0, image_it->second.cols);
      interpolator = new Interpolator(*grid);
    }

    // perform bootstrapping using KLT and the first 2 frames
    bootstrapFeatureKLT(patch, images_[patch.t_init_], image_it->second, interpolator);
  }

  delete grid;
  delete interpolator;
}

void HasteTracker::resetPatches(HastePatches &new_patches, std::vector<int> &lost_indices, const ImageBuffer::iterator &image_it) {
  const int &p = (params_.haste_patch_size - 1) / 2;
  cv::Mat I_x, I_y, I_x_padded, I_y_padded;

//  optimizer_.getLogGradients(image_it->second, I_x, I_y);
  padBorders(I_x, I_x_padded, p);
  padBorders(I_y, I_y_padded, p);

  for (int i = new_patches.size() - 1; i >= 0; i--) {
    int index = lost_indices[i];
    // for each lost feature decrement the ref counter of the optimizer (will free image gradients when no more
    // features use the image with timestamp patches_[index].t_init_
//    optimizer_.decrementCounter(patches_[index].t_init_);

    // reset lost patches with new ones
    HastePatch &reset_patch = new_patches[i];
    // reinitialize the image gradients of new features
//    const int x_min = reset_patch.getCenter().x - p;
//    const int y_min = reset_patch.getCenter().y - p;
//    cv::Mat p_I_x = I_x_padded.rowRange(y_min, y_min + 2 * p + 1).colRange(x_min, x_min + 2 * p + 1);
//    cv::Mat p_I_y = I_y_padded.rowRange(y_min, y_min + 2 * p + 1).colRange(x_min, x_min + 2 * p + 1);

//    auto grad = std::make_pair(p_I_x.clone(), p_I_y.clone());

    patches_[index].reset(reset_patch.getCenter(), reset_patch.t_init_);
    startTrack(index);
//    setBatchSize(patches_[index], params_.eklt_displacement_px);
//
    lost_indices.erase(lost_indices.begin() + i);
  }
}

void HasteTracker::bootstrapFeatureKLT(HastePatch &patch, const cv::Mat &last_image, const TiledImage &current_image, Interpolator* interpolator) {
  // bootstrap feature by initializing its warp and optical flow with KLT on successive images
  std::vector<cv::Point2f> points = {patch.init_center_};
  std::vector<cv::Point2f> next_points;

  // track feature for one frame
  std::vector<float> error;
  std::vector<uchar> status;
  cv::Size window(params_.eklt_lk_window_size, params_.eklt_lk_window_size);
  cv::calcOpticalFlowPyrLK(last_image, current_image, points, next_points, status, error, window,
                           params_.eklt_num_pyramidal_layers);

  // compute optical flow angle as direction where the feature moved
  double klt_delta_x = next_points[0].x - points[0].x;
  double klt_delta_y = next_points[0].y - points[0].y;
  double opt_flow_angle = std::atan2(klt_delta_y, klt_delta_x);
//  patch.flow_angle_ = opt_flow_angle;

//  // initialize warping as pure translation to new point
//  patch.warping_.at<double>(0, 2) = -(next_points[0].x - points[0].x);
//  patch.warping_.at<double>(1, 2) = -(next_points[0].y - points[0].y);
  patch.updateCenter(current_image_it_->first, next_points[0]);

  // check if new patch has been lost due to leaving the fov
  bool should_discard = bool(patch.getCenter().y < 0 || patch.getCenter().y >= params_.img_height || patch.getCenter().x < 0 ||
                             patch.getCenter().x >= params_.img_width);
  if (should_discard) {
    stopTrack(patch);
    patch.lost_ = true;
    lost_indices_.push_back(&patch - &patches_[0]);
  } else {
//    // this could  be used as "outlier rejection" - if the patch diverged already from the KLT estimate
//    double delta_x = fabs(next_points[0].x - patch.hypothesis_tracker_->x());
//    double delta_y = fabs(next_points[0].y - patch.hypothesis_tracker_->y());
//    double error = sqrt(delta_x* delta_x + delta_y*delta_y);
//    if (error > 5) {
//      std::cerr << "Patch completely off already: HASTE: " << patch.hypothesis_tracker_->x() << ", " << patch.hypothesis_tracker_->y() << " KLT: " << next_points[0] << std::endl;
//    }
    // fork extension: the template is built by the tracker (it uses HASTE internals), see
    // HasteTrackManager::bootstrapTrack in haste_track_manager.cpp
    double v_m;
    if (params_.haste_bootstrap_with_unit_length_of) {
      v_m = 1;
    } else {
      double distance = sqrt(klt_delta_x*klt_delta_x + klt_delta_y*klt_delta_y);
      v_m = distance / (current_image.getTimestamp() - patch.t_init_);
    }
    trackManager().bootstrapTrack(patch.getId(), current_image_it_->first, next_points[0].x, next_points[0].y,
                                  opt_flow_angle, v_m,
                                  [interpolator](double x, double y, double *g) { interpolator->Evaluate(y, x, g); });
    patch.initialized_ = true;
  }
}


void HasteTracker::onNewImageReceived() {
  if (params_.haste_bootstrap_from_frames) {
    // bootstrap patches that need to be due to new image
    bootstrapAllPossiblePatches(patches_, current_image_it_);
  }

  // replenish features if there are too few
  if (lost_indices_.size() > static_cast<size_t>(params_.haste_max_corners - params_.haste_min_corners))
    addFeatures(lost_indices_, current_image_it_);
}

void HasteTracker::discardPatch(AsyncPatch &async_patch) {
  HastePatch& patch = dynamic_cast<HastePatch&>(async_patch);
  stopTrack(patch);  // fork extension
  // if the patch has been lost record it in lost_indices_
  patch.lost_ = true;
  lost_indices_.push_back(&patch - &patches_[0]);

  if (patch.haste_running_) {
    ++det_stats_.lost_running;
    logFeatureEvent("lost", patch, patch.getCurrentTime(), patch.getCurrentTime() - patch.t_haste_init_);
  }
}
