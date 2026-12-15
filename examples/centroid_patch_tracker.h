//
// Example of a user-provided per-patch tracker (fork extension, see README.md "Replacing the HASTE tracker").
//
// This is NOT a good tracker; it only demonstrates the EventPatchTracker contract with something that moves:
// it collects the events inside a square window around its current position, uses the centroid of the first
// kBlock events after the seed as reference, and after every further kBlock events shifts its position by the
// displacement of the block centroid w.r.t. that reference. Replace it with your own (e.g. modified HASTE) tracker.
//

#pragma once

#include <x/haste/event_patch_tracker.h>

#include <cmath>

class CentroidPatchTracker : public x::EventPatchTracker {
public:
  static constexpr int kHalfSize = 15;  // same window as HASTE's 31x31 patch
  static constexpr int kBlock = 97;     // events per update, HASTE's kEventWindowSize

  CentroidPatchTracker(double t, double x, double y, double theta) : t_(t), x_(x), y_(y), theta_(theta) {}

  Update pushEvent(const x::Event &e) override {
    if (e.ts < t_ || std::abs(e.x - x_) > kHalfSize || std::abs(e.y - y_) > kHalfSize)
      return Update::kOutOfRange;

    sx_ += e.x;
    sy_ += e.y;
    if (++n_ < kBlock)
      return initialized_ ? Update::kRegular : Update::kInitializing;

    const double cx = sx_ / n_, cy = sy_ / n_;
    sx_ = sy_ = 0.0;
    n_ = 0;
    t_ = e.ts;
    if (!initialized_) {
      // first block: reference centroid, position stays at the seed
      initialized_ = true;
      ref_x_ = cx;
      ref_y_ = cy;
    } else {
      x_ += cx - ref_x_;
      y_ += cy - ref_y_;
      ref_x_ = cx;
      ref_y_ = cy;
    }
    return Update::kState;
  }

  double t() const override { return t_; }
  double x() const override { return x_; }
  double y() const override { return y_; }
  double theta() const override { return theta_; }

private:
  double t_, x_, y_, theta_;
  double sx_ = 0.0, sy_ = 0.0, ref_x_ = 0.0, ref_y_ = 0.0;
  int n_ = 0;
  bool initialized_ = false;
};
