// Visual SLAM for a phone on a ground robot (camera + IMU, any phone; no ARKit/ARCore needed).
//
// Front end: ORB-style features. Features below the horizon are projected onto the floor
// plane using gravity (phone IMU) and the camera height, which gives METRIC planar motion
// from a single camera: frame-to-keyframe 2-point RANSAC on the floor, fused with the gyro's yaw.
// When a platform VIO pose is supplied (ARKit / ARCore), it can drive odometry instead
// (odometry.source = auto | external) while the rest of the pipeline stays identical.
//
// Back end: keyframes every ~20 cm / ~17°, odometry edges, loop closures from descriptor
// matches re-verified on the floor, 2D pose-graph optimisation, relocalisation in a saved world.
// Feature points that are NOT on the floor are triangulated between keyframes; the ones in
// the robot's height band become obstacle evidence.
//
// Map: every observation is stored as a "scan" anchored to its keyframe, so after a loop
// closure the occupancy grid is re-rendered from the corrected keyframe poses.
#pragma once
#include <cstdint>
#include <string>
#include <vector>

#include "features.hpp"
#include "floor.hpp"
#include "geometry.hpp"
#include "grid.hpp"
#include "posegraph.hpp"

namespace px {

struct ScanRay {
    float angle, range;
    uint8_t hit;
};

struct Scan {
    SE2 rel;           // scan origin (level frame) in its keyframe
    int64_t t_ns = 0;
    uint32_t source = SRC_FLOOR;
    std::vector<ScanRay> rays;
};

struct Keyframe {
    int id = 0;
    int64_t t_ns = 0;
    SE2 odom;          // pose in the odom frame when created
    LevelCamera cam;
    std::vector<Keypoint> kps;
    std::vector<Descriptor> descs;
    std::vector<uint8_t> has_ground;
    std::vector<Vec2> ground;     // floor position of each keypoint in this keyframe's level frame
    std::vector<Scan> scans;
    std::vector<Vec3> landmarks;  // obstacle points (keyframe level frame, z = height above floor)
};

struct SlamParams {
    FeatureParams features;
    int min_inliers = 12;
    double min_inlier_ratio = 0.3;
    int ransac_iterations = 150;
    double pixel_error = 1.5;
    double gyro_weight = 0.6;      // weight of gyro yaw against visual yaw when both exist
    double kf_distance = 0.20, kf_angle = 0.30;
    int kf_min_tracked = 40;
    bool loop_enabled = true;
    double loop_radius = 1.5;
    int loop_min_inliers = 25;
    int loop_min_separation = 8;
    double max_range = 3.0;
    double robot_height = 0.35;    // landmarks between 3 cm and this height are obstacles
    std::string odometry_source = "auto";
    int lost_after_frames = 15;
    int restart_after_frames = 8;
    double scan_distance = 0.04, scan_angle = 0.06;
    int64_t scan_period_ns = 250000000;
    uint64_t rng_seed = 1;
};

struct FrameInput {
    int64_t t_ns;
    ImageView luma;
    const uint8_t* chroma = nullptr;
    int chroma_stride = 0;
    LevelCamera cam;
    bool has_gyro = false;
    double gyro_yaw_rate = 0;
    const uint8_t* mask = nullptr;
    int mask_stride = 0;
};

struct ExternalPose {
    bool valid = false;
    int64_t t_ns = 0;
    SE2 pose;              // level-frame pose in the external world
    int tracking = 0;
    std::string source;
};

struct DepthScan {
    bool valid = false;
    std::vector<ScanRay> rays;
    std::string source;
};

class Slam {
public:
    SlamParams p;
    FloorDetector floor;
    OccupancyGrid grid;
    PoseGraph graph;
    std::vector<Keyframe> kfs;
    int state = 0;  // PX_TRACK_*
    int current_kf = -1;
    SE2 odom;                 // current pose in odom
    int64_t last_t_ns = 0;
    int last_features = 0, last_inliers = 0, loop_closures = 0, restarts = 0;
    std::string odom_used = "none";
    FloorResult last_floor;
    std::vector<Keypoint> last_kps;      // for overlays ("frame" view)
    std::vector<uint8_t> last_ground;
    LevelCamera last_cam;
    std::vector<std::pair<int, int>> dynamic_cells;
    std::vector<int64_t> dynamic_expiry;
    bool map_reset_pending = false;   // the grid was re-rendered: consumers must take a snapshot
    double distance_since_loop = 0;
    ExternalPose ext, ext_prev_used;

    void reset();
    int process(const FrameInput& in, const DepthScan* depth);
    SE2 map_pose() const;            // current level-frame pose in map
    SE2 kf_map(int i) const { return graph.nodes[i]; }
    void rerender();
    bool relocalize_against_all(const FrameInput& in, const std::vector<Keypoint>& kps,
                                const std::vector<Descriptor>& ds, const std::vector<uint8_t>& hg,
                                const std::vector<Vec2>& g);
    void prune_dynamic(int64_t now);
    void seed(uint64_t s) { rng_ = Rng(s); }

private:
    Rng rng_{1};
    FeatureExtractor fx_;
    int lost_frames_ = 0;
    double fwd_speed_ = 0;
    double gyro_since_kf_ = 0;
    bool gyro_valid_since_kf_ = false;
    int64_t last_scan_t_ = 0;
    SE2 last_scan_pose_;
    int reloc_cursor_ = 0;
    SE2 ext_at_kf_;
    bool ext_at_kf_valid_ = false;

    void make_keyframe(const FrameInput& in, const std::vector<Keypoint>& kps, const std::vector<Descriptor>& ds,
                       const std::vector<uint8_t>& hg, const std::vector<Vec2>& g, const std::vector<Match>* matches,
                       const std::vector<int>* inlier_pairs, const std::vector<std::pair<int, int>>* pair_idx,
                       double edge_quality);
    bool match_to_keyframe(const Keyframe& kf, const std::vector<Descriptor>& ds, const std::vector<uint8_t>& hg,
                           const std::vector<Vec2>& g, int min_inliers, SE2& T_kf_cur, int& inliers,
                           std::vector<Match>* matches_out, std::vector<int>* inl_out,
                           std::vector<std::pair<int, int>>* pairs_out);
    void try_loop_closure(int k);
    void integrate_scan(int kf, const Scan& s, bool live);
};

}  // namespace px
