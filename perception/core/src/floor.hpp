// Free floor from one camera picture: which part of the floor ahead is visible and clear.
//
// Default: an appearance model of the floor learnt from the strip just ahead of the robot
// (the approach of studio/web/js/phone/perception.js, here in C++ and in metric floor
// coordinates). Each column of cells is followed up the picture until the floor stops; that
// boundary is projected onto the floor plane, so every column becomes a metric ray:
// free up to the boundary, an obstacle at the boundary, unknown beyond.
//
// A learned segmentation model can replace the appearance test through a floor mask
// (px_engine_set_floor_mask); the geometry after it is the same.
//
// Honest limits: an obstacle that looks like the floor is NOT seen (unsafe side), a floor that
// changes colour is read as an obstacle (safe side), overhangs that do not reach the floor
// (table tops) are not seen by this source at all. Landmarks and depth cover some of that.
#pragma once
#include <cstdint>
#include <vector>

#include "features.hpp"
#include "geometry.hpp"

namespace px {

struct FloorRay {
    float angle;   // bearing in the level frame, + = left
    float range;   // metres along the floor
    uint8_t hit;   // 1 = obstacle at the end, 0 = free up to range then unknown
};

struct FloorParams {
    int cell = 8;               // px (at 320x240)
    int strip_rows = 3;         // reference strip: bottom cell rows ...
    double strip_from = 0.3, strip_to = 0.7;  // ... across this part of the width
    int learn_frames = 3;
    double adapt = 0.04;
    double k = 3.0, tol_y = 22, tol_t = 35, tol_c = 9;  // texture strength changes with distance: weak cue
    double max_range = 3.0;
    double min_range = 0.05;
};

struct FloorResult {
    std::vector<FloorRay> rays;
    bool model_ready = false;
    bool strip_blocked = false;   // the reference strip itself does not look like floor
    double nearest_hit = 1e9;     // metres, any column
    // Cells from the image bottom up to each column's floor boundary (feature selection for odometry).
    int gx = 0, gy = 0, cell = 8;
    std::vector<uint8_t> floor_region;
    bool in_floor(float x, float y) const {
        if (floor_region.empty()) return true;
        int cx = (int)x / cell, cy = (int)y / cell;
        if (cx < 0 || cy < 0 || cx >= gx || cy >= gy) return false;
        return floor_region[(size_t)cy * gx + cx] != 0;
    }
};

class FloorDetector {
public:
    FloorParams p;
    void reset() { frames_ = 0; }
    // mask: optional (same size as luma, >0 = floor). chroma: optional NV12 UV plane.
    void detect(const ImageView& luma, const uint8_t* chroma, int chroma_stride, const uint8_t* mask, int mask_stride,
                const LevelCamera& cam, FloorResult& out);

private:
    struct Model { double mean[4] = {0}, var[4] = {0}; };
    Model m_;
    int frames_ = 0;
};

}  // namespace px
