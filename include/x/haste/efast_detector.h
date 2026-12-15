//
// Stand-in event-based feature detector (fork extension, see README.md).
//
// Corner events are found with eFAST:
//   E. Mueggler, C. Bartolozzi, D. Scaramuzza, "Fast Event-based Corner Detection", BMVC 2017.
//   http://rpg.ifi.uzh.ch/docs/BMVC17_Mueggler.pdf
//   - Surface of Active Events (SAE), one per polarity: Sec. 2, Eq. (2), p. 4 ("we separate the events by polarity
//     and process them independently", p. 4).
//   - Corner test: Sec. 2, p. 5 and Fig. 3: on the circle of radius 3 (16 px) there must be a contiguous arc of
//     3..6 pixels whose timestamps are all higher than all other pixels on that circle, and on the circle of
//     radius 4 (20 px) a contiguous arc of 4..8 pixels with the same property.
//   The arc test is a direct port of FastDetector::isFeature() of the authors' reference implementation
//   https://github.com/uzh-rpg/rpg_corner_events (commit e6c8862, corner_event_detector/src/fast_detector.cpp),
//   including its circle pixel coordinates. Differences: SAE indexed (row=y, col=x); sensor size from the params.
//
// Turning corner *events* into seed *features* (not part of eFAST, our choice for the stand-in):
//   1. only corner events with ts in [t_end - haste_efast_window_s, t_end] are used (shorter than the 50 ms
//      detection window, as eFAST corner events of a moving corner smear along its trajectory);
//   2. per-pixel corner-event counts are summed over a 3x3 neighbourhood (score);
//   3. greedy selection by decreasing score with a minimum score (haste_efast_min_score), a minimum distance to
//      active features and to already selected seeds (haste_detection_min_distance), and an image border
//      (HASTE patch half size), mirroring the masking done by AsyncFeatureTracker::extractFeatures for frames;
//   4. the seed timestamp is set to t_end, the end of the (full) detection window, like the user's detector does.

#pragma once

#include <x/haste/event_feature_detector.h>

namespace x {

  class EfastDetector : public EventFeatureDetector {
  public:
    EfastDetector(int width, int height, double corner_window_s, int min_score);

    void addEvent(const Event &e) override;

    std::vector<DetectedFeature> detect(const std::deque<Event> &window, double t_end,
                                        const std::vector<cv::Point2d> &active, int max_n,
                                        int min_distance, int border) override;

    /**
     * eFAST corner test (Mueggler et al. 2017, Sec. 2, p. 5, Fig. 3). Assumes the SAE has already been updated
     * with e.
     */
    bool isCorner(const Event &e) const;

  private:
    inline double sae(int pol, int x, int y) const { return sae_[pol][y * width_ + x]; }

    int width_, height_;
    double corner_window_s_;
    int min_score_;

    std::vector<double> sae_[2];
    std::deque<Event> corner_events_;  // corner events of the last corner_window_s_ seconds

    static const int kCircle3[16][2];
    static const int kCircle4[20][2];
  };

}
