//
// Example of a user-provided MULTI-TRACK tracker (fork extension, see README.md "Replacing the HASTE tracker" and
// include/x/haste/event_track_manager.h).
//
// Same toy tracking rule as CentroidPatchTracker (centroid_patch_tracker.h), but all tracks live in one object and
// a uniform grid finds the tracks an event can belong to, instead of passing every event to every track. It
// therefore produces exactly the same updates as `--tracker centroid`, which run_dataset uses as a check of the
// multi-track path. It is NOT a usable tracker for VIO; replace it with your own (e.g. multi-track HASTE).
//

#pragma once

#include <x/haste/event_track_manager.h>

#include <cmath>
#include <cstdint>
#include <unordered_map>
#include <vector>

class GridCentroidTrackManager : public x::EventTrackManager {
public:
  static constexpr int kHalfSize = 15;  // same window as HASTE's 31x31 patch
  static constexpr int kBlock = 97;     // events per update, HASTE's kEventWindowSize
  static constexpr double kCell = 32;   // > kHalfSize: an event can only belong to tracks in its own or adjacent cells

  void addTrack(int id, double t, double x, double y, double theta) override {
    Track tr;
    tr.t = t; tr.x = x; tr.y = y; tr.theta = theta;
    tr.cell = cellOf(x, y);
    tracks_[id] = tr;
    grid_[tr.cell].push_back(id);
  }

  void removeTrack(int id) override {
    auto it = tracks_.find(id);
    if (it == tracks_.end())
      return;
    unbucket(id, it->second.cell);
    tracks_.erase(it);
  }

  void pushEvent(const x::Event &e, std::vector<x::TrackUpdate> &updates) override {
    const auto [cx, cy] = cellXY(e.x, e.y);
    candidates_.clear();
    for (int dy = -1; dy <= 1; dy++) {
      for (int dx = -1; dx <= 1; dx++) {
        auto g = grid_.find(key(cx + dx, cy + dy));
        if (g != grid_.end())
          candidates_.insert(candidates_.end(), g->second.begin(), g->second.end());
      }
    }
    for (int id : candidates_) {
      Track &tr = tracks_.at(id);
      if (e.ts < tr.t || std::abs(e.x - tr.x) > kHalfSize || std::abs(e.y - tr.y) > kHalfSize)
        continue;  // out of range (also covers the reference-time guard: tr.t is the last reported time)

      tr.sx += e.x;
      tr.sy += e.y;
      if (++tr.n < kBlock) {
        if (tr.initialized)
          updates.push_back({id, x::TrackUpdateType::kRegular, tr.t, tr.x, tr.y, tr.theta});
        continue;
      }

      const double mx = tr.sx / tr.n, my = tr.sy / tr.n;
      tr.sx = tr.sy = 0.0;
      tr.n = 0;
      tr.t = e.ts;
      if (!tr.initialized) {
        tr.initialized = true;  // first block: reference centroid, position stays at the seed
      } else {
        tr.x += mx - tr.ref_x;
        tr.y += my - tr.ref_y;
        rebucket(id, tr);
      }
      tr.ref_x = mx;
      tr.ref_y = my;
      updates.push_back({id, x::TrackUpdateType::kState, tr.t, tr.x, tr.y, tr.theta});
    }
  }

  std::string name() const override { return "GridCentroidTrackManager"; }

private:
  struct Track {
    double t = 0, x = 0, y = 0, theta = 0;
    double sx = 0, sy = 0, ref_x = 0, ref_y = 0;
    int n = 0;
    bool initialized = false;
    int64_t cell = 0;
  };

  static std::pair<int, int> cellXY(double x, double y) {
    return {static_cast<int>(std::floor(x / kCell)), static_cast<int>(std::floor(y / kCell))};
  }
  static int64_t key(int cx, int cy) { return (static_cast<int64_t>(cx) << 32) ^ static_cast<uint32_t>(cy); }
  static int64_t cellOf(double x, double y) { const auto [cx, cy] = cellXY(x, y); return key(cx, cy); }

  void unbucket(int id, int64_t cell) {
    auto &v = grid_[cell];
    for (size_t i = 0; i < v.size(); i++)
      if (v[i] == id) { v[i] = v.back(); v.pop_back(); break; }
  }
  void rebucket(int id, Track &tr) {
    const int64_t c = cellOf(tr.x, tr.y);
    if (c == tr.cell) return;
    unbucket(id, tr.cell);
    tr.cell = c;
    grid_[c].push_back(id);
  }

  std::unordered_map<int, Track> tracks_;
  std::unordered_map<int64_t, std::vector<int>> grid_;
  std::vector<int> candidates_;
};
