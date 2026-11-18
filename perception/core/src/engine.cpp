// The engine behind the C API: SLAM + world model + navigation for one robot.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <string>

#include "../include/px/px_perception.h"
#include "attitude.hpp"
#include "json.hpp"
#include "nav.hpp"
#include "slam.hpp"

namespace px {

std::string base64_encode(const uint8_t* data, size_t n) {
    static const char* T = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    std::string out;
    out.reserve((n + 2) / 3 * 4);
    for (size_t i = 0; i < n; i += 3) {
        uint32_t v = (uint32_t)data[i] << 16;
        if (i + 1 < n) v |= (uint32_t)data[i + 1] << 8;
        if (i + 2 < n) v |= data[i + 2];
        out += T[(v >> 18) & 63];
        out += T[(v >> 12) & 63];
        out += i + 1 < n ? T[(v >> 6) & 63] : '=';
        out += i + 2 < n ? T[v & 63] : '=';
    }
    return out;
}

static const char* track_name(int s) {
    switch (s) {
        case PX_TRACK_INITIALIZING: return "initializing";
        case PX_TRACK_TRACKING: return "tracking";
        case PX_TRACK_LIMITED: return "limited";
        case PX_TRACK_LOST: return "lost";
        case PX_TRACK_RELOCALIZING: return "relocalizing";
    }
    return "unknown";
}

static const char* nav_name(int s) {
    switch (s) {
        case PX_NAV_IDLE: return "idle";
        case PX_NAV_DRIVING: return "driving";
        case PX_NAV_REACHED: return "reached";
        case PX_NAV_BLOCKED: return "blocked";
        case PX_NAV_NO_PATH: return "no_path";
        case PX_NAV_UNSAFE: return "unsafe";
        case PX_NAV_EXPLORED: return "explored";
    }
    return "unknown";
}

struct Place {
    std::string name;
    SE2 pose;
};

struct Engine {
    Slam slam;
    Navigator nav;
    std::string world_id = "world-0";
    std::string calibration_id = "uncalibrated";
    std::string clock_domain = "host_monotonic";
    std::string external_up = "y";
    double cam_height = 0.30, cam_pitch = 0.0;
    double mount_yaw = 0.0, lens_forward = 0.0;
    std::vector<Place> places;
    int64_t last_delta_rev = 0;
    int64_t last_nav_ns = 0;
    double frame_ms = 0;
    int64_t frames = 0;
    std::string out;
    VisualAttitude attitude;
    bool visual_attitude = true;      // gravity from vertical edges when a frame has no IMU gravity
    std::string attitude_source = "config";
    double attitude_conf = 0;

    // pending optional inputs for the next frame
    std::vector<uint8_t> mask;
    int mask_w = 0, mask_h = 0;
    std::vector<float> depth;
    int depth_w = 0, depth_h = 0;
    double dfx = 0, dfy = 0, dcx = 0, dcy = 0;
    std::string depth_source;
    DepthScan last_depth;

    SE2 base_from_level() const { return SE2(-lens_forward, 0, mount_yaw); }
    SE2 base_pose() const { return slam.map_pose() * base_from_level(); }
};

static bool configure(Engine& e, const char* cfg) {
    Json j;
    if (cfg && *cfg) {
        std::string err;
        if (!Json::parse(cfg, j, &err)) return false;
    }
    if (j.type != Json::Object) j.type = Json::Object;
    e.world_id = j.string("world_id", e.world_id);
    e.calibration_id = j.string("calibration_id", e.calibration_id);
    e.clock_domain = j.string("clock_domain", e.clock_domain);
    e.external_up = j.string("external_world_up", e.external_up);
    SlamParams& p = e.slam.p;
    p.rng_seed = (uint64_t)j.number("seed", 1);
    if (const Json* c = j.get("camera")) {
        e.cam_height = c->number("height_m", e.cam_height);
        e.cam_pitch = c->number("pitch_down_rad", e.cam_pitch);
    }
    if (const Json* m = j.get("mount")) {
        e.mount_yaw = m->number("yaw_rad", e.mount_yaw);
        e.lens_forward = m->number("lens_forward_m", e.lens_forward);
    }
    RobotProfile& r = e.nav.robot;
    if (const Json* rb = j.get("robot")) {
        r.robot_id = rb->string("id", r.robot_id);
        r.radius = rb->number("radius_m", r.radius);
        r.inflation = rb->number("inflation_m", r.inflation);
        r.max_v = rb->number("max_v", r.max_v);
        r.max_w = rb->number("max_w", r.max_w);
        r.accel = rb->number("accel", r.accel);
        r.w_accel = rb->number("w_accel", r.w_accel);
        r.stop_distance = rb->number("stop_distance_m", r.stop_distance);
        r.goal_tolerance = rb->number("goal_tolerance_m", r.goal_tolerance);
        p.robot_height = rb->number("height_m", p.robot_height);
    }
    r.reverse_sign = std::cos(e.mount_yaw) < 0 ? -1.0 : 1.0;
    if (const Json* m = j.get("map")) {
        e.slam.grid.p.resolution = m->number("resolution_m", e.slam.grid.p.resolution);
        p.max_range = m->number("max_range_m", p.max_range);
        e.slam.floor.p.max_range = p.max_range;
    }
    if (const Json* f = j.get("features")) {
        p.features.max_features = (int)f->number("max", p.features.max_features);
        p.features.fast_threshold = (int)f->number("fast_threshold", p.features.fast_threshold);
        p.features.cell = (int)f->number("cell_px", p.features.cell);
    }
    if (const Json* o = j.get("odometry")) {
        p.odometry_source = o->string("source", p.odometry_source);
        p.gyro_weight = o->number("gyro_weight", p.gyro_weight);
        p.min_inliers = (int)o->number("min_inliers", p.min_inliers);
    }
    if (const Json* k = j.get("keyframe")) {
        p.kf_distance = k->number("distance_m", p.kf_distance);
        p.kf_angle = k->number("angle_rad", p.kf_angle);
    }
    if (const Json* l = j.get("loop")) {
        p.loop_enabled = l->boolean("enabled", p.loop_enabled);
        p.loop_radius = l->number("radius_m", p.loop_radius);
        p.loop_min_inliers = (int)l->number("min_inliers", p.loop_min_inliers);
    }
    if (const Json* at = j.get("attitude")) {
        e.visual_attitude = at->boolean("visual", e.visual_attitude);
    }
    if (const Json* fl = j.get("floor")) {
        e.slam.floor.p.cell = (int)fl->number("cell_px", e.slam.floor.p.cell);
        e.slam.floor.p.k = fl->number("k", e.slam.floor.p.k);
        e.slam.floor.p.strip_rows = (int)fl->number("strip_rows", e.slam.floor.p.strip_rows);
        e.slam.floor.p.tol_y = fl->number("tol_y", e.slam.floor.p.tol_y);
        e.slam.floor.p.tol_t = fl->number("tol_t", e.slam.floor.p.tol_t);
        e.slam.floor.p.tol_c = fl->number("tol_c", e.slam.floor.p.tol_c);
    }
    return true;
}

static void depth_to_rays(Engine& e, const LevelCamera& cam, DepthScan& out) {
    out = DepthScan();
    if (e.depth.empty()) return;
    const int bins = 48;
    double hfov = 2 * std::atan(e.depth_w * 0.5 / e.dfx) + 0.2;
    std::vector<float> obst(bins, 1e9f), flo(bins, 0.f);
    const double hmax = e.slam.p.robot_height;
    for (int v = 0; v < e.depth_h; v += 3)
        for (int u = 0; u < e.depth_w; u += 3) {
            float d = e.depth[(size_t)v * e.depth_w + u];
            if (!(d > 0.05f) || d > 8.f) continue;
            Vec3 rc((u - e.dcx) / e.dfx * d, (v - e.dcy) / e.dfy * d, d);
            Vec3 pL = cam.R_L_c * rc;
            pL.z += cam.height;
            double r = std::hypot(pL.x, pL.y);
            if (r > e.slam.p.max_range || r < 0.05) continue;
            double ang = std::atan2(pL.y, pL.x);
            int b = (int)((ang + hfov / 2) / hfov * bins);
            if (b < 0 || b >= bins) continue;
            if (pL.z > 0.05 && pL.z < hmax) obst[b] = std::min(obst[b], (float)r);
            else if (std::fabs(pL.z) < 0.04) flo[b] = std::max(flo[b], (float)r);
        }
    for (int b = 0; b < bins; b++) {
        float ang = (float)(-hfov / 2 + (b + 0.5) * hfov / bins);
        if (obst[b] < 1e8f) out.rays.push_back({ang, obst[b], 1});
        else if (flo[b] > 0) out.rays.push_back({ang, flo[b], 0});
    }
    out.valid = !out.rays.empty();
    out.source = e.depth_source;
}

static void write_pose(Engine& e, JW& w) {
    SE2 b = e.base_pose();
    double c = std::cos(b.theta), s = std::sin(b.theta);
    // Uncertainty grows with distance since the last loop closure (a stated model, not a filter).
    double sxy = 0.01 + 0.03 * e.slam.distance_since_loop, sth = 0.01 + 0.02 * e.slam.distance_since_loop;
    w.obj();
    w.key("type").str("pose_estimate");
    w.key("timestamp_ns").integer(e.slam.last_t_ns);
    w.key("clock_domain").str(e.clock_domain);
    w.key("frame_id").str("map");
    w.key("child_frame_id").str("base_link");
    w.key("x").num(b.x);
    w.key("y").num(b.y);
    w.key("yaw").num(b.theta);
    w.key("transform_se3").arr();
    double T[16] = {c, -s, 0, b.x, s, c, 0, b.y, 0, 0, 1, 0, 0, 0, 0, 1};
    for (double v : T) w.num(v);
    w.end_arr();
    w.key("covariance_6x6").arr();
    for (int i = 0; i < 36; i++) {
        double v = 0;
        if (i == 0 || i == 7) v = sxy * sxy;
        else if (i == 14) v = 1e-4;
        else if (i == 21 || i == 28) v = 1e-3;
        else if (i == 35) v = sth * sth;
        w.num(v);
    }
    w.end_arr();
    w.key("tracking_state").str(track_name(e.slam.state));
    w.key("source_id").str(std::string("px_vslam_ground[") + e.slam.odom_used + "]");
    w.key("calibration_id").str(e.calibration_id);
    w.key("map_revision").integer(e.slam.grid.revision);
    w.end_obj();
}

static void write_tiles(Engine& e, JW& w, const std::vector<int64_t>& keys, bool reset, bool advance) {
    const OccupancyGrid& g = e.slam.grid;
    w.obj();
    w.key("type").str("map_delta");
    w.key("world_id").str(e.world_id);
    w.key("previous_revision").integer(advance ? e.last_delta_rev : 0);
    w.key("next_revision").integer(g.revision);
    w.key("timestamp_ns").integer(e.slam.last_t_ns);
    w.key("reset").boolean(reset);
    w.key("resolution_m").num(g.p.resolution);
    w.key("tile_size").integer(kTile);
    w.key("encoding").str("int8 log-odds x 25, row-major, row 0 = lowest y");
    w.key("tiles").arr();
    std::vector<uint8_t> q(kTile * kTile);
    for (int64_t k : keys) {
        auto it = g.tiles().find(k);
        if (it == g.tiles().end()) continue;
        const Tile& t = it->second;
        for (int i = 0; i < kTile * kTile; i++) {
            int v = (int)std::lround(t.lo[i] * 25.f);
            v = std::max(-127, std::min(127, v));
            q[i] = (uint8_t)(int8_t)v;
        }
        w.obj();
        w.key("tx").integer(OccupancyGrid::key_x(k));
        w.key("ty").integer(OccupancyGrid::key_y(k));
        w.key("revision").integer(t.revision);
        w.key("last_observed_ns").integer(t.last_observed_ns);
        w.key("sources").arr();
        if (t.sources & SRC_FLOOR) w.str("camera_floor");
        if (t.sources & SRC_LANDMARK) w.str("triangulated_landmarks");
        if (t.sources & SRC_DEPTH) w.str("depth");
        if (t.sources & SRC_EXTERNAL) w.str("external");
        w.end_arr();
        w.key("data").str(base64_encode(q.data(), q.size()));
        w.end_obj();
    }
    w.end_arr();
    w.end_obj();
    if (advance) e.last_delta_rev = g.revision;
}

static double nearest_ahead(const Engine& e) {
    double best = 1e9, half = e.nav.robot.radius + 0.05;
    auto scan = [&](float ang, float range, bool hit) {
        if (!hit) return;
        double x = range * std::cos(ang), y = range * std::sin(ang);
        if (x > 0 && std::fabs(y) < half) best = std::min(best, x);
    };
    for (const auto& r : e.slam.last_floor.rays) scan(r.angle, r.range, r.hit);
    if (e.last_depth.valid)
        for (const auto& r : e.last_depth.rays) scan(r.angle, r.range, r.hit);
    return best;
}

// ---- persistence ------------------------------------------------------------------------------

template <typename T> static void wr(std::ofstream& f, const T& v) { f.write((const char*)&v, sizeof(T)); }
template <typename T> static bool rd(std::ifstream& f, T& v) { return (bool)f.read((char*)&v, sizeof(T)); }

static int save_world(Engine& e, const char* dir) {
    namespace fs = std::filesystem;
    std::error_code ec;
    fs::create_directories(dir, ec);
    if (ec) return -1;
    const Slam& s = e.slam;
    {
        std::ofstream f(fs::path(dir) / "world.bin", std::ios::binary);
        if (!f) return -2;
        f.write("PXW1", 4);
        wr(f, (int32_t)s.kfs.size());
        for (const auto& k : s.kfs) {
            wr(f, (int32_t)k.id); wr(f, k.t_ns);
            wr(f, k.odom.x); wr(f, k.odom.y); wr(f, k.odom.theta);
            wr(f, k.cam.K.fx); wr(f, k.cam.K.fy); wr(f, k.cam.K.cx); wr(f, k.cam.K.cy);
            wr(f, (int32_t)k.cam.K.width); wr(f, (int32_t)k.cam.K.height);
            for (double v : k.cam.R_L_c.m) wr(f, v);
            wr(f, k.cam.height);
            wr(f, (int32_t)k.kps.size());
            for (size_t i = 0; i < k.kps.size(); i++) {
                wr(f, k.kps[i].x); wr(f, k.kps[i].y); wr(f, k.kps[i].angle); wr(f, k.kps[i].score);
                f.write((const char*)k.descs[i].d, 32);
                wr(f, k.has_ground[i]); wr(f, k.ground[i].x); wr(f, k.ground[i].y);
            }
            wr(f, (int32_t)k.scans.size());
            for (const auto& sc : k.scans) {
                wr(f, sc.rel.x); wr(f, sc.rel.y); wr(f, sc.rel.theta); wr(f, sc.t_ns); wr(f, sc.source);
                wr(f, (int32_t)sc.rays.size());
                for (const auto& r : sc.rays) { wr(f, r.angle); wr(f, r.range); wr(f, r.hit); }
            }
            wr(f, (int32_t)k.landmarks.size());
            for (const auto& l : k.landmarks) { wr(f, l.x); wr(f, l.y); wr(f, l.z); }
        }
    }
    JW w;
    w.obj();
    w.key("schema_version").integer(1);
    w.key("world_id").str(e.world_id);
    w.key("revision").integer(s.grid.revision);
    w.key("frame_id").str("map");
    w.key("resolution_m").num(s.grid.p.resolution);
    w.key("calibration_id").str(e.calibration_id);
    w.key("robot_id").str(e.nav.robot.robot_id);
    w.key("loop_closures").integer(s.loop_closures);
    w.key("keyframes").arr();
    for (size_t i = 0; i < s.kfs.size(); i++) {
        w.obj();
        w.key("id").integer(s.kfs[i].id);
        w.key("x").num(s.graph.nodes[i].x, 9); w.key("y").num(s.graph.nodes[i].y, 9); w.key("theta").num(s.graph.nodes[i].theta, 9);
        w.end_obj();
    }
    w.end_arr();
    w.key("edges").arr();
    for (const auto& ed : s.graph.edges) {
        w.obj();
        w.key("i").integer(ed.i); w.key("j").integer(ed.j);
        w.key("x").num(ed.z.x, 9); w.key("y").num(ed.z.y, 9); w.key("theta").num(ed.z.theta, 9);
        w.key("info").arr().num(ed.info[0], 9).num(ed.info[1], 9).num(ed.info[2], 9).end_arr();
        w.key("loop").boolean(ed.loop);
        w.end_obj();
    }
    w.end_arr();
    w.key("places").arr();
    for (const auto& p : e.places) {
        w.obj();
        w.key("name").str(p.name);
        w.key("x").num(p.pose.x, 9); w.key("y").num(p.pose.y, 9); w.key("theta").num(p.pose.theta, 9);
        w.end_obj();
    }
    w.end_arr();
    w.end_obj();
    std::ofstream jf(fs::path(dir) / "world.json");
    if (!jf) return -3;
    jf << w.s << "\n";
    return 0;
}

static int load_world(Engine& e, const char* dir) {
    namespace fs = std::filesystem;
    std::ifstream jf(fs::path(dir) / "world.json");
    if (!jf) return -1;
    std::string text((std::istreambuf_iterator<char>(jf)), std::istreambuf_iterator<char>());
    Json j;
    if (!Json::parse(text.c_str(), j)) return -2;
    std::ifstream f(fs::path(dir) / "world.bin", std::ios::binary);
    char magic[4];
    if (!f || !f.read(magic, 4) || std::memcmp(magic, "PXW1", 4)) return -3;
    Slam& s = e.slam;
    s.reset();
    int32_t n = 0;
    rd(f, n);
    for (int32_t i = 0; i < n; i++) {
        Keyframe k;
        int32_t id, w, h, nk;
        rd(f, id); rd(f, k.t_ns); k.id = id;
        rd(f, k.odom.x); rd(f, k.odom.y); rd(f, k.odom.theta);
        rd(f, k.cam.K.fx); rd(f, k.cam.K.fy); rd(f, k.cam.K.cx); rd(f, k.cam.K.cy);
        rd(f, w); rd(f, h); k.cam.K.width = w; k.cam.K.height = h;
        for (double& v : k.cam.R_L_c.m) rd(f, v);
        rd(f, k.cam.height);
        rd(f, nk);
        if (nk < 0 || nk > 100000) return -4;
        k.kps.resize(nk); k.descs.resize(nk); k.has_ground.resize(nk); k.ground.resize(nk);
        for (int32_t q = 0; q < nk; q++) {
            rd(f, k.kps[q].x); rd(f, k.kps[q].y); rd(f, k.kps[q].angle); rd(f, k.kps[q].score);
            f.read((char*)k.descs[q].d, 32);
            rd(f, k.has_ground[q]); rd(f, k.ground[q].x); rd(f, k.ground[q].y);
        }
        int32_t ns;
        rd(f, ns);
        if (ns < 0 || ns > 10000000) return -4;
        k.scans.resize(ns);
        for (auto& sc : k.scans) {
            int32_t nr;
            rd(f, sc.rel.x); rd(f, sc.rel.y); rd(f, sc.rel.theta); rd(f, sc.t_ns); rd(f, sc.source);
            rd(f, nr);
            if (nr < 0 || nr > 100000) return -4;
            sc.rays.resize(nr);
            for (auto& r : sc.rays) { rd(f, r.angle); rd(f, r.range); rd(f, r.hit); }
        }
        int32_t nl;
        rd(f, nl);
        if (nl < 0 || nl > 1000000) return -4;
        k.landmarks.resize(nl);
        for (auto& l : k.landmarks) { rd(f, l.x); rd(f, l.y); rd(f, l.z); }
        if (!f) return -4;
        s.kfs.push_back(std::move(k));
    }
    const Json* kj = j.get("keyframes");
    if (!kj || kj->type != Json::Array || (int)kj->arr.size() != n) return -5;
    for (const auto& k : kj->arr) s.graph.nodes.push_back(SE2(k.number("x", 0), k.number("y", 0), k.number("theta", 0)));
    if (const Json* ej = j.get("edges"))
        for (const auto& ed : ej->arr) {
            PoseEdge pe{(int)ed.number("i", 0), (int)ed.number("j", 0),
                        SE2(ed.number("x", 0), ed.number("y", 0), ed.number("theta", 0)), {1, 1, 1}, ed.boolean("loop", false)};
            if (const Json* inf = ed.get("info"))
                for (int q = 0; q < 3 && q < (int)inf->arr.size(); q++) pe.info[q] = inf->arr[q].num;
            s.graph.edges.push_back(pe);
        }
    e.places.clear();
    if (const Json* pj = j.get("places"))
        for (const auto& p : pj->arr)
            e.places.push_back({p.string("name", ""), SE2(p.number("x", 0), p.number("y", 0), p.number("theta", 0))});
    e.world_id = j.string("world_id", e.world_id);
    s.loop_closures = (int)j.number("loop_closures", 0);
    s.rerender();
    s.state = s.kfs.empty() ? PX_TRACK_INITIALIZING : PX_TRACK_RELOCALIZING;
    s.current_kf = s.kfs.empty() ? -1 : 0;
    return 0;
}

}  // namespace px

using namespace px;

struct px_engine {
    Engine e;
};

extern "C" {

int px_api_version(void) { return PX_API_VERSION; }

px_engine* px_engine_create(const char* config_json) {
    px_engine* h = new px_engine();
    if (!configure(h->e, config_json)) { delete h; return nullptr; }
    h->e.slam.reset();
    h->e.slam.seed(h->e.slam.p.rng_seed);
    return h;
}

void px_engine_destroy(px_engine* h) { delete h; }

int px_engine_reset(px_engine* h) {
    if (!h) return -1;
    h->e.slam.reset();
    h->e.attitude = VisualAttitude();
    h->e.nav.set_goal(GOAL_NONE, Vec2(), "");
    h->e.places.clear();
    return 0;
}

int px_engine_set_floor_mask(px_engine* h, const uint8_t* mask, int32_t w, int32_t hh, int32_t stride) {
    if (!h || !mask || w <= 0 || hh <= 0) return -1;
    Engine& e = h->e;
    e.mask.resize((size_t)w * hh);
    for (int y = 0; y < hh; y++) std::memcpy(&e.mask[(size_t)y * w], mask + (size_t)y * stride, w);
    e.mask_w = w;
    e.mask_h = hh;
    return 0;
}

int px_engine_set_depth(px_engine* h, const float* depth, int32_t w, int32_t hh, int32_t stride, double fx, double fy,
                        double cx, double cy, const char* source_id) {
    if (!h || !depth || w <= 0 || hh <= 0 || fx <= 0 || fy <= 0) return -1;
    Engine& e = h->e;
    e.depth.resize((size_t)w * hh);
    for (int y = 0; y < hh; y++) std::memcpy(&e.depth[(size_t)y * w], depth + (size_t)y * stride, sizeof(float) * w);
    e.depth_w = w; e.depth_h = hh;
    e.dfx = fx; e.dfy = fy; e.dcx = cx; e.dcy = cy;
    e.depth_source = source_id ? source_id : "depth";
    return 0;
}

int px_engine_ingest_external_pose(px_engine* h, int64_t t, const double* T, int tracking, const char* source) {
    if (!h || !T) return -1;
    Engine& e = h->e;
    Vec3 pos(T[3], T[7], T[11]);
    Vec3 fwd(T[2], T[6], T[10]);  // optical axis (camera z) in the world
    double px_, py_, fx_, fy_;
    if (e.external_up == "z") { px_ = pos.x; py_ = pos.y; fx_ = fwd.x; fy_ = fwd.y; }
    else { px_ = pos.x; py_ = -pos.z; fx_ = fwd.x; fy_ = -fwd.z; }  // y up (ARKit, ARCore): x, -z span the floor
    ExternalPose& x = e.slam.ext;
    x.valid = true;
    x.t_ns = t;
    x.pose = SE2(px_, py_, std::atan2(fy_, fx_));
    x.tracking = tracking;
    x.source = source ? source : "external";
    return 0;
}

int px_engine_process_frame(px_engine* h, const px_frame* f) {
    if (!h || !f || !f->luma || f->width <= 0 || f->height <= 0 || f->fx <= 0) return -1;
    Engine& e = h->e;
    auto t0 = std::chrono::steady_clock::now();
    Intrinsics K;
    K.fx = f->fx; K.fy = f->fy; K.cx = f->cx; K.cy = f->cy; K.width = f->width; K.height = f->height;
    Vec3 grav;
    if (f->has_gravity) {
        grav = Vec3(f->gravity_cam[0], f->gravity_cam[1], f->gravity_cam[2]);
        e.attitude_source = "imu";
        e.attitude_conf = 1.0;
    } else if (e.visual_attitude) {
        // No IMU: tilt and roll from the vertical vanishing point, seeded with the mount pitch.
        ImageView iv;
        iv.data = f->luma; iv.width = f->width; iv.height = f->height;
        iv.stride = f->luma_stride > 0 ? f->luma_stride : f->width;
        AttitudeResult ar = e.attitude.update(iv, K, LevelCamera::gravity_from_pitch(e.cam_pitch));
        grav = ar.gravity;
        e.attitude_conf = ar.confidence;
        e.attitude_source = ar.updated ? "visual_vertical_edges" : "visual_hold";
    } else {
        grav = LevelCamera::gravity_from_pitch(e.cam_pitch);
        e.attitude_source = "config_pitch";
        e.attitude_conf = 0;
    }
    FrameInput in;
    in.t_ns = f->timestamp_ns;
    in.luma.data = f->luma;
    in.luma.width = f->width;
    in.luma.height = f->height;
    in.luma.stride = f->luma_stride > 0 ? f->luma_stride : f->width;
    in.chroma = f->chroma_uv;
    in.chroma_stride = f->chroma_stride;
    in.cam.set(K, grav, f->camera_height_m > 0 ? f->camera_height_m : e.cam_height);
    if (f->has_gyro) {
        Vec3 w_L = in.cam.R_L_c * Vec3(f->gyro_cam[0], f->gyro_cam[1], f->gyro_cam[2]);
        in.has_gyro = true;
        in.gyro_yaw_rate = w_L.z;
    }
    if (!e.mask.empty() && e.mask_w == f->width && e.mask_h == f->height) {
        in.mask = e.mask.data();
        in.mask_stride = e.mask_w;
    }
    depth_to_rays(e, in.cam, e.last_depth);
    int st = e.slam.process(in, e.last_depth.valid ? &e.last_depth : nullptr);
    e.mask.clear();
    e.depth.clear();
    e.frames++;
    double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    e.frame_ms = e.frames == 1 ? ms : 0.9 * e.frame_ms + 0.1 * ms;  // moving average
    return st;
}

int px_engine_set_goal(px_engine* h, const char* goal_json) {
    if (!h || !goal_json) return -1;
    Engine& e = h->e;
    Json j;
    if (!Json::parse(goal_json, j) || j.type != Json::Object) return -2;
    std::string type = j.string("goal_type", "");
    std::string id = j.string("goal_id", type);
    if (type == "stop") { e.nav.set_goal(GOAL_STOP, Vec2(), id); return 0; }
    if (type == "explore_frontier") { e.nav.set_goal(GOAL_EXPLORE, Vec2(), id); return 0; }
    if (type == "navigate_to_pose") {
        if (!j.get("x") || !j.get("y")) return -3;
        e.nav.set_goal(GOAL_POSE, Vec2(j.number("x", 0), j.number("y", 0)), id);
        return 0;
    }
    if (type == "navigate_to_place") {
        std::string name = j.string("place", "");
        for (const auto& p : e.places)
            if (p.name == name) { e.nav.set_goal(GOAL_POSE, Vec2(p.pose.x, p.pose.y), id); return 0; }
        return -4;  // unknown place: never invent a destination
    }
    return -5;
}

int px_engine_add_place(px_engine* h, const char* name) {
    if (!h || !name || !*name || h->e.slam.state != PX_TRACK_TRACKING) return -1;
    Engine& e = h->e;
    for (auto& p : e.places)
        if (p.name == name) { p.pose = e.base_pose(); return 0; }
    e.places.push_back({name, e.base_pose()});
    return 0;
}

int px_engine_nav_command(px_engine* h, int64_t now, px_nav_command* out) {
    if (!h || !out) return -1;
    Engine& e = h->e;
    double dt = e.last_nav_ns ? (now - e.last_nav_ns) * 1e-9 : 0.1;
    e.last_nav_ns = now;
    bool pose_ok = e.slam.state == PX_TRACK_TRACKING && now - e.slam.last_t_ns < 300000000LL;
    bool perception_ok = (e.slam.last_floor.model_ready || e.last_depth.valid) && now - e.slam.last_t_ns < 300000000LL;
    NavOutput no;
    e.nav.tick(now, e.slam.map_pose(), pose_ok, perception_ok, nearest_ahead(e), e.slam.grid, e.slam.dynamic_cells, dt, no);
    out->timestamp_ns = now;
    out->v = no.v * e.nav.robot.reverse_sign;
    out->w = no.w;
    out->ttl_ms = 300;
    out->status = no.status;
    out->active = (no.v != 0 || no.w != 0) ? 1 : 0;
    return 0;
}

const char* px_engine_get_json(px_engine* h, const char* what) {
    if (!h || !what) return "{}";
    Engine& e = h->e;
    std::string w_(what);
    JW w;
    if (w_ == "pose") {
        write_pose(e, w);
    } else if (w_ == "status") {
        const Slam& s = e.slam;
        w.obj();
        w.key("type").str("perception_status");
        w.key("api_version").integer(PX_API_VERSION);
        w.key("timestamp_ns").integer(s.last_t_ns);
        w.key("tracking_state").str(track_name(s.state));
        w.key("odometry").str(s.odom_used);
        w.key("attitude").str(e.attitude_source);
        w.key("attitude_confidence").num(e.attitude_conf, 3);
        {
            Vec3 g = s.last_cam.R_L_c.row(2) * -1.0;  // gravity in the camera frame
            w.key("camera_pitch_deg").num(std::asin(std::max(-1.0, std::min(1.0, g.z))) * 180 / kPi, 4);
            w.key("camera_roll_deg").num(std::atan2(-g.x, g.y) * 180 / kPi, 4);
        }
        w.key("features").integer(s.last_features);
        w.key("inliers").integer(s.last_inliers);
        w.key("keyframes").integer((long long)s.kfs.size());
        w.key("loop_closures").integer(s.loop_closures);
        w.key("tracking_restarts").integer(s.restarts);
        w.key("map_revision").integer(s.grid.revision);
        w.key("tiles").integer((long long)s.grid.tiles().size());
        w.key("floor_model_ready").boolean(s.last_floor.model_ready);
        w.key("floor_strip_blocked").boolean(s.last_floor.strip_blocked);
        double na = nearest_ahead(e);
        if (na < 1e8) w.key("nearest_obstacle_ahead_m").num(na); else w.key("nearest_obstacle_ahead_m").null();
        w.key("depth_source").str(e.last_depth.valid ? e.last_depth.source : "");
        w.key("frame_ms_avg").num(e.frame_ms, 4);
        w.key("frames").integer(e.frames);
        w.key("distance_since_loop_m").num(s.distance_since_loop, 4);
        w.key("nav_status").str(nav_name(e.nav.status));
        w.key("nav_reason").str(e.nav.reason);
        w.key("robot_id").str(e.nav.robot.robot_id);
        w.key("world_id").str(e.world_id);
        w.end_obj();
    } else if (w_ == "delta") {
        bool reset = e.slam.map_reset_pending;
        std::vector<int64_t> keys = e.slam.grid.take_dirty();
        if (reset) {
            keys.clear();
            for (auto& kv : e.slam.grid.tiles()) keys.push_back(kv.first);
            e.slam.map_reset_pending = false;
        }
        write_tiles(e, w, keys, reset, true);
    } else if (w_ == "snapshot") {
        std::vector<int64_t> keys;
        for (auto& kv : e.slam.grid.tiles()) keys.push_back(kv.first);
        write_tiles(e, w, keys, true, false);
    } else if (w_ == "frame") {
        // Last frame's keypoints (pixels; g = on the floor) and floor rays (level frame), for overlays.
        const Slam& s = e.slam;
        w.obj();
        w.key("type").str("frame_overlay");
        w.key("timestamp_ns").integer(s.last_t_ns);
        SE2 lp = s.map_pose();
        w.key("level_pose").arr().num(lp.x, 6).num(lp.y, 6).num(lp.theta, 6).end_arr();
        // Where the horizon is in the picture for the gravity / pitch in use (check the mount).
        double hu0, hv0, hu1, hv1;
        if (s.last_cam.K.fx > 0 && s.last_cam.project(Vec3(100, 30, s.last_cam.height), hu0, hv0) &&
            s.last_cam.project(Vec3(100, -30, s.last_cam.height), hu1, hv1))
            w.key("horizon").arr().num(hu0, 5).num(hv0, 5).num(hu1, 5).num(hv1, 5).end_arr();
        w.key("keypoints").arr();
        for (size_t i = 0; i < s.last_kps.size(); i++)
            w.arr().num(s.last_kps[i].x, 4).num(s.last_kps[i].y, 4).integer(i < s.last_ground.size() ? s.last_ground[i] : 0).end_arr();
        w.end_arr();
        w.key("floor_rays").arr();
        for (auto& r : s.last_floor.rays) w.arr().num(r.angle, 4).num(r.range, 4).integer(r.hit).end_arr();
        w.end_arr();
        w.end_obj();
    } else if (w_ == "path") {
        w.obj();
        w.key("type").str("path");
        w.key("goal_id").str(e.nav.goal_id);
        w.key("points").arr();
        for (auto& p : e.nav.path) w.arr().num(p.x, 5).num(p.y, 5).end_arr();
        w.end_arr();
        w.end_obj();
    } else if (w_ == "frontiers") {
        w.obj();
        w.key("type").str("frontiers");
        w.key("points").arr();
        for (auto& p : e.nav.frontiers) w.arr().num(p.x, 5).num(p.y, 5).end_arr();
        w.end_arr();
        w.end_obj();
    } else if (w_ == "places") {
        w.obj();
        w.key("type").str("places");
        w.key("places").arr();
        for (auto& p : e.places) {
            w.obj();
            w.key("name").str(p.name);
            w.key("x").num(p.pose.x); w.key("y").num(p.pose.y); w.key("theta").num(p.pose.theta);
            w.end_obj();
        }
        w.end_arr();
        w.end_obj();
    } else if (w_ == "keyframes") {
        w.obj();
        w.key("type").str("keyframes");
        w.key("keyframes").arr();
        for (size_t i = 0; i < e.slam.kfs.size(); i++) {
            const SE2& n = e.slam.graph.nodes[i];
            w.arr().num(n.x, 5).num(n.y, 5).num(n.theta, 5).integer((long long)e.slam.kfs[i].landmarks.size()).end_arr();
        }
        w.end_arr();
        w.key("loops").arr();
        for (auto& ed : e.slam.graph.edges)
            if (ed.loop) w.arr().integer(ed.i).integer(ed.j).end_arr();
        w.end_arr();
        w.key("landmarks").arr();
        for (size_t i = 0; i < e.slam.kfs.size(); i++)
            for (auto& l : e.slam.kfs[i].landmarks) {
                Vec2 p = e.slam.graph.nodes[i] * Vec2(l.x, l.y);
                w.arr().num(p.x, 4).num(p.y, 4).num(l.z, 3).end_arr();
            }
        w.end_arr();
        w.end_obj();
    } else if (w_ == "world") {
        w.obj();
        w.key("type").str("world_model");
        w.key("world_id").str(e.world_id);
        w.key("schema_version").integer(1);
        w.key("revision").integer(e.slam.grid.revision);
        w.key("frame_graph_ref").str("map <- odom <- level(camera floor) <- base_link");
        w.key("pose_graph_ref").str("keyframes");
        w.key("geometry_tiles_ref").str("keyframes.landmarks");
        w.key("occupancy_tiles_ref").str("snapshot");
        w.key("semantic_index_ref").null();
        w.key("topological_graph_ref").str("places");
        w.key("derived_views").arr().str("robot_specific_traversability").str("global_costmap").end_arr();
        w.end_obj();
    } else {
        w.obj().end_obj();
    }
    e.out = w.s;
    return e.out.c_str();
}

int px_engine_get_grid(px_engine* h, uint8_t* out, int32_t capacity, px_grid_info* info) {
    if (!h || !info) return -1;
    const OccupancyGrid& g = h->e.slam.grid;
    int x0, y0, x1, y1;
    if (!g.bounds(x0, y0, x1, y1)) { x0 = y0 = 0; x1 = y1 = -1; }
    info->resolution = g.p.resolution;
    info->origin_x = x0 * g.p.resolution;
    info->origin_y = y0 * g.p.resolution;
    info->width = x1 - x0 + 1;
    info->height = y1 - y0 + 1;
    info->revision = g.revision;
    if (!out) return 0;
    if ((int64_t)info->width * info->height > capacity) return -2;
    for (int y = 0; y < info->height; y++)
        for (int x = 0; x < info->width; x++) out[(size_t)y * info->width + x] = g.state(x0 + x, y0 + y);
    for (auto& c : h->e.slam.dynamic_cells) {
        int x = c.first - x0, y = c.second - y0;
        if (x >= 0 && y >= 0 && x < info->width && y < info->height) out[(size_t)y * info->width + x] = CELL_DYNAMIC;
    }
    return 0;
}

int px_resize_plane(const uint8_t* src, int32_t w, int32_t h, int32_t stride, int32_t ch, uint8_t* dst, int32_t dw,
                    int32_t dh) {
    if (!src || !dst || w <= 0 || h <= 0 || dw <= 0 || dh <= 0 || ch < 1 || ch > 4) return -1;
    for (int y = 0; y < dh; y++) {
        int y0 = (int)((int64_t)y * h / dh), y1 = std::max(y0 + 1, (int)((int64_t)(y + 1) * h / dh));
        for (int x = 0; x < dw; x++) {
            int x0 = (int)((int64_t)x * w / dw), x1 = std::max(x0 + 1, (int)((int64_t)(x + 1) * w / dw));
            for (int c = 0; c < ch; c++) {
                uint32_t sum = 0;
                for (int yy = y0; yy < y1; yy++) {
                    const uint8_t* row = src + (size_t)yy * stride;
                    for (int xx = x0; xx < x1; xx++) sum += row[xx * ch + c];
                }
                dst[((size_t)y * dw + x) * ch + c] = (uint8_t)(sum / (uint32_t)((y1 - y0) * (x1 - x0)));
            }
        }
    }
    return 0;
}

int px_engine_save(px_engine* h, const char* dir) { return h && dir ? save_world(h->e, dir) : -1; }
int px_engine_load(px_engine* h, const char* dir) { return h && dir ? load_world(h->e, dir) : -1; }

}  // extern "C"
