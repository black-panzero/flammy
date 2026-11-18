// Visual attitude: gravity from the picture, for cameras without an IMU (PC / USB / Pi cameras).
//
// Rooms are full of vertical edges (wall corners, door frames, furniture and table legs). All of
// them meet at the vertical vanishing point, whose direction in the camera frame IS gravity (up to
// sign). Each strong edge pixel defines the plane through the camera centre that contains its edge;
// a vertical edge's plane contains the gravity direction, so gravity is the direction most
// orthogonal to those plane normals (smallest eigenvector, robustly reweighted around the
// previous estimate). Gives pitch and roll every frame; yaw comes from visual odometry.
//
// Limits: needs some vertical structure in view (a bare floor or a blank wall gives low
// confidence and the previous estimate / mount pitch is kept); assumes the edges it uses really
// are vertical (sloped roofs or leaning objects bias it).
#pragma once
#include <cstdint>

#include "features.hpp"
#include "geometry.hpp"

namespace px {

struct AttitudeResult {
    Vec3 gravity;          // unit "down" in the camera optical frame
    double confidence = 0; // 0..1
    int support = 0;       // edge pixels that agreed
    bool updated = false;
};

class VisualAttitude {
public:
    double max_tilt_change = 0.17;   // rad (~10 deg) between frames: larger changes are rejected
    double gate = 0.26;              // |n . g| below this counts as a vertical-edge candidate (~15 deg)
    int min_support = 25;
    void reset(const Vec3& g) { g_ = g.normalized(); init_ = true; }
    bool initialised() const { return init_; }
    AttitudeResult update(const ImageView& img, const Intrinsics& K, const Vec3& fallback);

private:
    Vec3 g_;
    bool init_ = false;
};

}  // namespace px
