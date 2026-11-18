// Camera geometry for a ground robot.
//
// Frames (contracts: frames): camera optical (x right, y down, z forward); "level" frame L = the
// camera's footprint on the floor: origin on the floor under the lens, z up (against gravity),
// x = optical axis projected onto the floor. The SLAM state is the SE2 pose of L in odom / map;
// base_link is a fixed SE2 offset from L (mount yaw + lens offset), see Mount.
#pragma once
#include <cmath>
#include <vector>

#include "pxmath.hpp"

namespace px {

struct Intrinsics {
    double fx = 0, fy = 0, cx = 0, cy = 0;
    int width = 0, height = 0;
};

struct LevelCamera {
    Intrinsics K;
    Mat3 R_L_c;        // camera optical -> level
    double height = 0.3;

    // gravity_c: unit "down" vector in camera optical coordinates.
    void set(const Intrinsics& k, const Vec3& gravity_c, double h) {
        K = k;
        height = h;
        Vec3 up = (gravity_c * -1.0).normalized();
        Vec3 z(0, 0, 1);
        Vec3 f = z - up * z.dot(up);
        if (f.norm() < 1e-6) f = Vec3(0, -1, 0) - up * Vec3(0, -1, 0).dot(up);  // looking straight down
        f = f.normalized();
        Vec3 left = up.cross(f);
        R_L_c = Mat3::rows(f, left, up);
    }
    static Vec3 gravity_from_pitch(double pitch_down) { return {0, std::cos(pitch_down), std::sin(pitch_down)}; }

    Vec3 ray_level(double u, double v) const {
        return R_L_c * Vec3((u - K.cx) / K.fx, (v - K.cy) / K.fy, 1.0);
    }
    // Floor intersection in L (x, y). Rejects rays that do not point down by at least min_down
    // (tan of the angle below the horizon) or land beyond max_range.
    bool ground(double u, double v, Vec2& out, double min_down = 0.06, double max_range = 4.0) const {
        Vec3 r = ray_level(u, v);
        double horiz = std::sqrt(r.x * r.x + r.y * r.y);
        if (r.z >= -min_down * horiz) return false;
        double t = height / -r.z;
        out = Vec2(r.x * t, r.y * t);
        return out.norm() <= max_range;
    }
    // Project a point given in L (metres, z up from the floor) to pixels.
    bool project(const Vec3& pL, double& u, double& v) const {
        Vec3 pc = R_L_c.transpose() * Vec3(pL.x, pL.y, pL.z - height);
        if (pc.z <= 1e-3) return false;
        u = K.fx * pc.x / pc.z + K.cx;
        v = K.fy * pc.y / pc.z + K.cy;
        return true;
    }
    // Image row where the floor at distance d straight ahead (column u) appears; used by the
    // floor detector to know which cells can be floor at all.
};

// Distance-dependent tolerance for a floor point: one pixel at distance d spans about d^2 / (f h).
inline double ground_tolerance(double d, double f, double h, double px_err) {
    return 0.01 + px_err * d * d / std::max(1e-3, f * h);
}

struct GroundPair {
    Vec2 cur, prev;  // the same floor feature in the current and previous level frames
    double tol;
};

// RANSAC (2-point) + weighted refit: T such that prev ≈ T * cur, i.e. the current level frame's
// pose in the previous one. Returns the inlier count.
int ransac_se2(const std::vector<GroundPair>& pairs, int iterations, Rng& rng, SE2& best_T,
               std::vector<int>& inliers, double max_rot = 0.8);

// Fit translation only with a fixed rotation (used when the gyro is trusted more than vision).
SE2 fit_translation(const std::vector<GroundPair>& pairs, const std::vector<int>& idx, double theta);

// Two-view triangulation of a point seen from two level-frame poses (in a common world frame).
// Returns false on low parallax or a point behind either camera.
bool triangulate(const LevelCamera& c1, const SE2& T1, double u1, double v1, const LevelCamera& c2, const SE2& T2,
                 double u2, double v2, Vec3& out_world, double min_parallax_rad = 0.03);

}  // namespace px
