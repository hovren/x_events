//
// Stand-in event-based feature detector, see include/x/haste/efast_detector.h for references.
//

#include <x/haste/efast_detector.h>

#include <algorithm>
#include <cmath>
#include <opencv2/imgproc/imgproc.hpp>

using namespace x;

// Circle pixel offsets {dx, dy}, copied from rpg_corner_events (commit e6c8862)
// corner_event_detector/src/fast_detector.cpp, FastDetector::FastDetector(). Radius 3 and 4 circles of Fig. 3(a)
// in Mueggler et al., BMVC 2017.
const int EfastDetector::kCircle3[16][2] = {{0, 3}, {1, 3}, {2, 2}, {3, 1},
                                            {3, 0}, {3, -1}, {2, -2}, {1, -3},
                                            {0, -3}, {-1, -3}, {-2, -2}, {-3, -1},
                                            {-3, 0}, {-3, 1}, {-2, 2}, {-1, 3}};
const int EfastDetector::kCircle4[20][2] = {{0, 4}, {1, 4}, {2, 3}, {3, 2},
                                            {4, 1}, {4, 0}, {4, -1}, {3, -2},
                                            {2, -3}, {1, -4}, {0, -4}, {-1, -4},
                                            {-2, -3}, {-3, -2}, {-4, -1}, {-4, 0},
                                            {-4, 1}, {-3, 2}, {-2, 3}, {-1, 4}};

EfastDetector::EfastDetector(int width, int height, double corner_window_s, int min_score)
  : width_(width), height_(height), corner_window_s_(corner_window_s), min_score_(min_score) {
  sae_[0].assign(static_cast<size_t>(width_) * height_, 0.0);
  sae_[1].assign(static_cast<size_t>(width_) * height_, 0.0);
}

void EfastDetector::addEvent(const Event &e) {
  if (e.x >= width_ || e.y >= height_)
    return;
  // SAE update, Eq. (2) of Mueggler et al. 2017, one surface per polarity (p. 4)
  sae_[e.polarity ? 1 : 0][e.y * width_ + e.x] = e.ts;

  if (isCorner(e))
    corner_events_.push_back(e);

  while (!corner_events_.empty() && corner_events_.front().ts < e.ts - corner_window_s_)
    corner_events_.pop_front();
}

namespace {
  // One circle of the eFAST test: is there an arc of length in [min_len, max_len] whose timestamps are all higher
  // than all other timestamps on the circle? Port of the loop body of FastDetector::isFeature() (rpg_corner_events).
  template<int N, class SaeFn>
  bool hasArc(const int (&circle)[N][2], int min_len, int max_len, int x, int y, SaeFn sae) {
    for (int i = 0; i < N; i++) {
      for (int streak_size = min_len; streak_size <= max_len; streak_size++) {
        // first arc element must be at least as recent as its predecessor
        if (sae(x + circle[i][0], y + circle[i][1]) <
            sae(x + circle[(i - 1 + N) % N][0], y + circle[(i - 1 + N) % N][1]))
          continue;
        // last arc element must be at least as recent as its successor
        if (sae(x + circle[(i + streak_size - 1) % N][0], y + circle[(i + streak_size - 1) % N][1]) <
            sae(x + circle[(i + streak_size) % N][0], y + circle[(i + streak_size) % N][1]))
          continue;

        double min_t = sae(x + circle[i][0], y + circle[i][1]);
        for (int j = 1; j < streak_size; j++)
          min_t = std::min(min_t, sae(x + circle[(i + j) % N][0], y + circle[(i + j) % N][1]));

        bool did_break = false;
        for (int j = streak_size; j < N; j++) {
          if (sae(x + circle[(i + j) % N][0], y + circle[(i + j) % N][1]) >= min_t) {
            did_break = true;
            break;
          }
        }
        if (!did_break)
          return true;
      }
    }
    return false;
  }
}

bool EfastDetector::isCorner(const Event &e) const {
  // only check if not too close to the border (radius of the outer circle)
  const int cs = 4;
  if (e.x < cs || e.x >= width_ - cs || e.y < cs || e.y >= height_ - cs)
    return false;

  const int pol = e.polarity ? 1 : 0;
  auto sae_fn = [this, pol](int x, int y) { return sae(pol, x, y); };

  // inner circle (radius 3): arc of 3..6 pixels; outer circle (radius 4): arc of 4..8 pixels (Sec. 2, p. 5)
  return hasArc(kCircle3, 3, 6, e.x, e.y, sae_fn) && hasArc(kCircle4, 4, 8, e.x, e.y, sae_fn);
}

std::vector<DetectedFeature> EfastDetector::detect(const std::deque<Event> &window, double t_end,
                                                   const std::vector<cv::Point2d> &active, int max_n,
                                                   int min_distance, int border) {
  (void) window; // eFAST runs on the event stream via addEvent(); only its corner events of the last
                 // corner_window_s_ seconds before t_end are used here.
  std::vector<DetectedFeature> out;
  if (max_n <= 0)
    return out;

  // 1) per-pixel corner-event histogram of the short stand-in window
  cv::Mat counts = cv::Mat::zeros(height_, width_, CV_32F);
  for (const auto &c : corner_events_)
    if (c.ts >= t_end - corner_window_s_ && c.ts <= t_end)
      counts.at<float>(c.y, c.x) += 1.f;

  // 2) score = 3x3 neighbourhood sum
  cv::Mat score;
  cv::boxFilter(counts, score, CV_32F, cv::Size(3, 3), cv::Point(-1, -1), false, cv::BORDER_CONSTANT);

  struct Cand { float s; int x, y; };
  std::vector<Cand> cands;
  for (int y = border; y < height_ - border; y++) {
    const float* row = score.ptr<float>(y);
    for (int x = border; x < width_ - border; x++)
      if (row[x] >= static_cast<float>(min_score_))
        cands.push_back({row[x], x, y});
  }
  std::sort(cands.begin(), cands.end(), [](const Cand &a, const Cand &b) { return a.s > b.s; });

  // 3) greedy non-maximum suppression w.r.t. active features and already selected seeds
  const double d2 = static_cast<double>(min_distance) * min_distance;
  auto far_enough = [d2](const cv::Point2d &p, const cv::Point2d &q) {
    const double dx = p.x - q.x, dy = p.y - q.y;
    return dx * dx + dy * dy >= d2;
  };

  for (const auto &c : cands) {
    if (static_cast<int>(out.size()) >= max_n)
      break;
    const cv::Point2d p(c.x, c.y);
    bool ok = true;
    for (const auto &a : active)
      if (!far_enough(p, a)) { ok = false; break; }
    if (ok)
      for (const auto &f : out)
        if (!far_enough(p, f.pt)) { ok = false; break; }
    if (ok)
      // 4) seed timestamp faked to the end of the full detection window
      out.push_back({p, t_end, c.s});
  }
  return out;
}
