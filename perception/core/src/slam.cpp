#include "slam.hpp"

#include <algorithm>
#include <cmath>
#include <set>

#include "../include/px/px_perception.h"

namespace px {

void Slam::reset() {
    kfs.clear();
    graph = PoseGraph();
    grid.clear();
    grid.bump_revision();
    floor.reset();
    state = PX_TRACK_INITIALIZING;
    current_kf = -1;
    odom = SE2();
    last_t_ns = 0;
    loop_closures = 0;
    lost_frames_ = 0;
    fwd_speed_ = 0;
    gyro_since_kf_ = 0;
    gyro_valid_since_kf_ = false;
    dynamic_cells.clear();
    dynamic_expiry.clear();
    map_reset_pending = true;
    distance_since_loop = 0;
    ext = ExternalPose();
    ext_at_kf_valid_ = false;
}

SE2 Slam::map_pose() const {
    if (current_kf < 0) return odom;
    return graph.nodes[current_kf] * (kfs[current_kf].odom.inverse() * odom);
}

void Slam::prune_dynamic(int64_t now) {
    size_t w = 0;
    for (size_t i = 0; i < dynamic_cells.size(); i++)
        if (dynamic_expiry[i] > now) { dynamic_cells[w] = dynamic_cells[i]; dynamic_expiry[w] = dynamic_expiry[i]; w++; }
    dynamic_cells.resize(w);
    dynamic_expiry.resize(w);
}

bool Slam::match_to_keyframe(const Keyframe& kf, const std::vector<Descriptor>& ds, const std::vector<uint8_t>& hg,
                             const std::vector<Vec2>& g, int min_inliers, SE2& T, int& inliers,
                             std::vector<Match>* matches_out, std::vector<int>* inl_out,
                             std::vector<std::pair<int, int>>* pairs_out) {
    std::vector<Match> m;
    match_descriptors(kf.descs, ds, 64, 0.85f, m);
    std::vector<GroundPair> pairs;
    std::vector<std::pair<int, int>> pidx;
    const double f = 0.5 * (kf.cam.K.fx + kf.cam.K.fy);
    for (size_t k = 0; k < m.size(); k++) {
        int a = m[k].a, b = m[k].b;
        if (!kf.has_ground[a] || !hg[b]) continue;
        double d = std::max(kf.ground[a].norm(), g[b].norm());
        pairs.push_back({g[b], kf.ground[a], ground_tolerance(d, f, std::min(kf.cam.height, 1.0), p.pixel_error)});
        pidx.push_back({a, b});
    }
    std::vector<int> inl;
    inliers = ransac_se2(pairs, p.ransac_iterations, rng_, T, inl);
    // A consistent floor needs most floor matches to agree; otherwise it is likely not the floor
    // (camera not looking at the floor, or something big moving in view).
    if (inliers < (int)(p.min_inlier_ratio * pairs.size())) inliers = std::min(inliers, min_inliers - 1);
    if (matches_out) *matches_out = m;
    if (inl_out) *inl_out = inl;
    if (pairs_out) *pairs_out = pidx;
    if (inliers < min_inliers) return false;
    // Re-fit with the gyro if trusted, done by the caller (needs gyro state).
    (void)pairs;
    return true;
}

void Slam::integrate_scan(int kf, const Scan& s, bool) {
    SE2 T = graph.nodes[kf] * s.rel;
    Vec2 o(T.x, T.y);
    for (const auto& r : s.rays) {
        Vec2 e = T * Vec2(r.range * std::cos(r.angle), r.range * std::sin(r.angle));
        grid.ray(o, e, r.hit != 0, s.t_ns, s.source);
    }
}

void Slam::rerender() {
    grid.clear();
    for (size_t k = 0; k < kfs.size(); k++) {
        for (const auto& s : kfs[k].scans) integrate_scan((int)k, s, false);
        const SE2& T = graph.nodes[k];
        for (const auto& l : kfs[k].landmarks) grid.point(T * Vec2(l.x, l.y), 0.6f, kfs[k].t_ns, SRC_LANDMARK);
    }
    grid.bump_revision();
    grid.mark_all_dirty();
    map_reset_pending = true;
}

void Slam::make_keyframe(const FrameInput& in, const std::vector<Keypoint>& kps, const std::vector<Descriptor>& ds,
                         const std::vector<uint8_t>& hg, const std::vector<Vec2>& g, const std::vector<Match>* matches,
                         const std::vector<int>* inl, const std::vector<std::pair<int, int>>* pidx, double quality) {
    Keyframe k;
    k.id = kfs.empty() ? 0 : kfs.back().id + 1;
    k.t_ns = in.t_ns;
    k.odom = odom;
    k.cam = in.cam;
    k.kps = kps;
    k.descs = ds;
    k.has_ground = hg;
    k.ground = g;
    if (kfs.empty()) {
        graph.nodes.push_back(SE2());
    } else {
        const Keyframe& prev = kfs[current_kf];
        SE2 z = prev.odom.inverse() * odom;
        graph.nodes.push_back(graph.nodes[current_kf] * z);
        double len = std::hypot(z.x, z.y);
        double sxy = (0.01 + 0.05 * len) / std::max(0.2, quality), sth = (0.01 + 0.05 * std::fabs(z.theta)) / std::max(0.2, quality);
        PoseEdge e{current_kf, (int)kfs.size(), z, {1 / (sxy * sxy), 1 / (sxy * sxy), 1 / (sth * sth)}, false};
        graph.edges.push_back(e);
        distance_since_loop += len;
        // Triangulate matched features that are not on the floor: obstacle evidence.
        if (matches && inl && pidx) {
            std::set<int> ground_inlier_a;
            for (int i : *inl) ground_inlier_a.insert((*pidx)[i].first);
            SE2 inv = odom.inverse();
            for (const auto& m : *matches) {
                if (ground_inlier_a.count(m.a)) continue;
                const Keypoint& ka = prev.kps[m.a];
                const Keypoint& kb = kps[m.b];
                Vec3 P;
                if (!triangulate(prev.cam, prev.odom, ka.x, ka.y, in.cam, odom, kb.x, kb.y, P)) continue;
                Vec2 local = inv * Vec2(P.x, P.y);
                double range = local.norm();
                if (P.z < 0.06 || P.z > p.robot_height || range > 2.5 || local.x < 0.05) continue;
                k.landmarks.push_back(Vec3(local.x, local.y, P.z));
            }
        }
    }
    kfs.push_back(std::move(k));
    current_kf = (int)kfs.size() - 1;
    const SE2& T = graph.nodes[current_kf];
    for (const auto& l : kfs[current_kf].landmarks) grid.point(T * Vec2(l.x, l.y), 0.6f, in.t_ns, SRC_LANDMARK);
    gyro_since_kf_ = 0;
    gyro_valid_since_kf_ = in.has_gyro;
    ext_at_kf_valid_ = ext.valid;
    ext_at_kf_ = ext.pose;
    try_loop_closure(current_kf);
}

void Slam::try_loop_closure(int k) {
    if (!p.loop_enabled || k < p.loop_min_separation) return;
    const Keyframe& kc = kfs[k];
    const SE2 mk = graph.nodes[k];
    std::vector<std::pair<double, int>> cand;
    double radius = p.loop_radius + 0.05 * distance_since_loop;
    for (int i = 0; i + p.loop_min_separation <= k; i++) {
        double d = std::hypot(graph.nodes[i].x - mk.x, graph.nodes[i].y - mk.y);
        double dth = std::fabs(wrap_angle(graph.nodes[i].theta - mk.theta));
        if (d < radius && dth < 1.2) cand.push_back({d + 0.3 * dth, i});
    }
    std::sort(cand.begin(), cand.end());
    for (size_t c = 0; c < cand.size() && c < 3; c++) {
        int i = cand[c].second;
        SE2 T;
        int inl = 0;
        if (!match_to_keyframe(kfs[i], kc.descs, kc.has_ground, kc.ground, p.loop_min_inliers, T, inl, nullptr, nullptr, nullptr))
            continue;
        SE2 pred = graph.nodes[i].inverse() * mk;
        double jump = std::hypot(pred.x - T.x, pred.y - T.y), jth = std::fabs(wrap_angle(pred.theta - T.theta));
        if (jump > 1.0 || jth > 0.8) continue;  // implausible: likely a repeated texture
        if (jump < 0.01 && jth < 0.005) return; // already consistent: nothing to correct
        double s = 0.02, st = 0.02;
        graph.edges.push_back({i, k, T, {1 / (s * s), 1 / (s * s), 1 / (st * st)}, true});
        graph.optimize(10);
        loop_closures++;
        distance_since_loop = 0;
        rerender();
        return;
    }
}

bool Slam::relocalize_against_all(const FrameInput&, const std::vector<Keypoint>&, const std::vector<Descriptor>& ds,
                                  const std::vector<uint8_t>& hg, const std::vector<Vec2>& g) {
    if (kfs.empty()) return false;
    int n = (int)kfs.size();
    int tries = std::min(n, 25);
    int best = -1, best_inl = 0;
    SE2 best_T;
    for (int t = 0; t < tries; t++) {
        int i = (reloc_cursor_ + t) % n;
        SE2 T;
        int inl = 0;
        if (match_to_keyframe(kfs[i], ds, hg, g, p.loop_min_inliers, T, inl, nullptr, nullptr, nullptr) && inl > best_inl) {
            best = i; best_inl = inl; best_T = T;
        }
    }
    reloc_cursor_ = (reloc_cursor_ + tries) % n;
    if (best < 0) return false;
    // Re-anchor odometry on the map: from here odom == map until the next loop closure.
    for (size_t j = 0; j < kfs.size(); j++) kfs[j].odom = graph.nodes[j];
    odom = graph.nodes[best] * best_T;
    current_kf = best;
    gyro_since_kf_ = best_T.theta;
    lost_frames_ = 0;
    ext_at_kf_valid_ = false;
    return true;
}

int Slam::process(const FrameInput& in, const DepthScan* depth) {
    prune_dynamic(in.t_ns);
    std::vector<Keypoint> kps;
    std::vector<Descriptor> ds;
    fx_.extract(in.luma, p.features, kps, ds);
    // Free floor first: odometry uses only features inside the region that looks like floor, so
    // furniture corners low in the picture are not mistaken for floor points.
    floor.detect(in.luma, in.chroma, in.chroma_stride, in.mask, in.mask_stride, in.cam, last_floor);
    const bool use_region = last_floor.model_ready && !last_floor.floor_region.empty();
    std::vector<uint8_t> hg(kps.size(), 0);
    std::vector<Vec2> g(kps.size());
    int nground = 0;
    for (size_t i = 0; i < kps.size(); i++) {
        if (use_region && !last_floor.in_floor(kps[i].x, kps[i].y)) continue;
        if (in.cam.ground(kps[i].x, kps[i].y, g[i], 0.06, p.max_range)) { hg[i] = 1; nground++; }
    }
    last_features = (int)kps.size();
    last_kps = kps;
    last_cam = in.cam;
    last_ground = hg;
    double dt = last_t_ns ? (in.t_ns - last_t_ns) * 1e-9 : 0.0;
    if (dt < 0 || dt > 1.0) dt = 0;
    if (in.has_gyro) gyro_since_kf_ += in.gyro_yaw_rate * dt;
    else gyro_valid_since_kf_ = false;

    if (state == PX_TRACK_RELOCALIZING) {
        if (!relocalize_against_all(in, kps, ds, hg, g)) { last_t_ns = in.t_ns; return state; }
        state = PX_TRACK_TRACKING;
    }

    if (kfs.empty()) {
        if ((int)kps.size() >= 30 && nground >= 15) {
            odom = SE2();
            make_keyframe(in, kps, ds, hg, g, nullptr, nullptr, nullptr, 1.0);
            state = PX_TRACK_TRACKING;
        } else {
            state = PX_TRACK_INITIALIZING;
        }
        last_t_ns = in.t_ns;
        if (state != PX_TRACK_TRACKING) return state;
    }

    // ---- Motion: frame to current keyframe -------------------------------------------------
    std::vector<Match> matches;
    std::vector<int> inl;
    std::vector<std::pair<int, int>> pidx;
    SE2 T;
    int ninl = 0;
    bool vo_ok = match_to_keyframe(kfs[current_kf], ds, hg, g, p.min_inliers, T, ninl, &matches, &inl, &pidx);
    last_inliers = ninl;
    bool want_ext = p.odometry_source == "external" || p.odometry_source == "auto";
    bool ext_ok = want_ext && ext.valid && ext.tracking == PX_TRACK_TRACKING && std::llabs(in.t_ns - ext.t_ns) < 150000000LL &&
                  ext_at_kf_valid_;
    bool ok = false;
    double quality = 1.0;
    const Keyframe& kf = kfs[current_kf];
    if (ext_ok) {
        T = ext_at_kf_.inverse() * ext.pose;
        odom_used = "external:" + ext.source;
        ok = true;
    } else if (vo_ok && p.odometry_source != "external") {
        if (gyro_valid_since_kf_ && p.gyro_weight > 0) {
            // Fuse yaw, then re-solve the translation on the same floor inliers.
            std::vector<GroundPair> pairs;
            const double f = 0.5 * (kf.cam.K.fx + kf.cam.K.fy);
            for (auto& pr : pidx) {
                double d = std::max(kf.ground[pr.first].norm(), g[pr.second].norm());
                pairs.push_back({g[pr.second], kf.ground[pr.first], ground_tolerance(d, f, kf.cam.height, p.pixel_error)});
            }
            double th = wrap_angle(T.theta + p.gyro_weight * wrap_angle(gyro_since_kf_ - T.theta));
            T = fit_translation(pairs, inl, th);
            odom_used = "visual+gyro";
        } else {
            odom_used = "visual";
        }
        quality = std::min(1.0, ninl / 40.0);
        ok = true;
    }
    if (ok) {
        SE2 newodom = kf.odom * T;
        if (dt > 0) {  // forward speed estimate for dead reckoning through short losses
            SE2 step = odom.inverse() * newodom;
            fwd_speed_ = 0.7 * fwd_speed_ + 0.3 * (step.x / dt);
        }
        odom = newodom;
        lost_frames_ = 0;
        state = PX_TRACK_TRACKING;
    } else {
        lost_frames_++;
        if (gyro_valid_since_kf_) odom.theta = wrap_angle(kf.odom.theta + gyro_since_kf_);
        // Constant forward speed, decaying: better than assuming the robot stopped.
        fwd_speed_ *= 0.97;
        odom.x += std::cos(odom.theta) * fwd_speed_ * dt;
        odom.y += std::sin(odom.theta) * fwd_speed_ * dt;
        odom_used = gyro_valid_since_kf_ ? "gyro only" : "none";
        state = lost_frames_ >= p.lost_after_frames ? PX_TRACK_LOST : PX_TRACK_LIMITED;
        if (state == PX_TRACK_LOST && relocalize_against_all(in, kps, ds, hg, g)) {
            state = PX_TRACK_TRACKING;
        } else if (lost_frames_ >= p.restart_after_frames && nground >= 30) {
            // Restart tracking from here: a new keyframe chained to the last one by dead reckoning
            // (gyro yaw, unknown translation) with a weak edge, so a later loop closure can fix it.
            make_keyframe(in, kps, ds, hg, g, nullptr, nullptr, nullptr, 0.1);
            lost_frames_ = 0;
            restarts++;
            state = PX_TRACK_LIMITED;
            last_t_ns = in.t_ns;
            return state;
        }
    }

    // ---- Keyframes ----------------------------------------------------------------------------
    if (state == PX_TRACK_TRACKING) {
        SE2 rel = kfs[current_kf].odom.inverse() * odom;
        double moved = std::hypot(rel.x, rel.y), turned = std::fabs(rel.theta);
        // Few inliers left means the view is changing: refresh the keyframe, but only after real
        // motion (a person walking through a still camera's view must not spawn keyframes).
        bool weak = !ext_ok && ninl < p.kf_min_tracked && nground >= p.kf_min_tracked && (moved > 0.05 || turned > 0.08);
        bool need = moved > p.kf_distance || turned > p.kf_angle || weak;
        if (need && nground >= 15) {
            bool have = vo_ok && !ext_ok;
            make_keyframe(in, kps, ds, hg, g, have ? &matches : nullptr, have ? &inl : nullptr, have ? &pidx : nullptr,
                          quality);
        }
    }

    // ---- Free floor, obstacles, scans ---------------------------------------------------------
    if (state == PX_TRACK_TRACKING) {
        SE2 mp = map_pose();
        SE2 rel = kfs[current_kf].odom.inverse() * odom;
        bool moved = std::hypot(odom.x - last_scan_pose_.x, odom.y - last_scan_pose_.y) > p.scan_distance ||
                     std::fabs(wrap_angle(odom.theta - last_scan_pose_.theta)) > p.scan_angle ||
                     in.t_ns - last_scan_t_ > p.scan_period_ns;
        auto add_scan = [&](uint32_t src, const std::vector<ScanRay>& rays) {
            Scan s;
            s.rel = rel;
            s.t_ns = in.t_ns;
            s.source = src;
            s.rays = rays;
            kfs[current_kf].scans.push_back(s);
            integrate_scan(current_kf, kfs[current_kf].scans.back(), true);
        };
        std::vector<ScanRay> rays;
        if (last_floor.model_ready)
            for (const auto& r : last_floor.rays) rays.push_back({r.angle, r.range, r.hit});
        // Everything seen as an obstacle right now is also a transient obstacle (1.5 s), so the
        // planner reacts before the static map has accumulated enough evidence.
        auto add_dynamic = [&](const std::vector<ScanRay>& rs) {
            for (const auto& r : rs)
                if (r.hit) {
                    Vec2 e = mp * Vec2(r.range * std::cos(r.angle), r.range * std::sin(r.angle));
                    dynamic_cells.push_back({grid.world_to_cell(e.x), grid.world_to_cell(e.y)});
                    dynamic_expiry.push_back(in.t_ns + 1500000000LL);
                }
        };
        add_dynamic(rays);
        if (depth && depth->valid) add_dynamic(depth->rays);
        if (moved) {
            if (!rays.empty()) add_scan(SRC_FLOOR, rays);
            if (depth && depth->valid && !depth->rays.empty()) add_scan(SRC_DEPTH, depth->rays);
            last_scan_t_ = in.t_ns;
            last_scan_pose_ = odom;
            grid.bump_revision();
        }
    }
    last_t_ns = in.t_ns;
    return state;
}

}  // namespace px
