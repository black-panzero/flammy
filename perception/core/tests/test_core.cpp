// Core unit tests (no framework): build with CMake (px_core_tests) or
//   g++ -std=c++17 -O2 -Iinclude -Isrc tests/test_core.cpp src/*.cpp -o px_core_tests && ./px_core_tests
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <string>
#include <vector>

#include "features.hpp"
#include "geometry.hpp"
#include "grid.hpp"
#include "json.hpp"
#include "nav.hpp"
#include "posegraph.hpp"
#include "px/px_perception.h"

using namespace px;

static int g_fail = 0, g_pass = 0;
#define CHECK(cond, ...)                                                   \
    do {                                                                   \
        if (cond) g_pass++;                                                \
        else { g_fail++; std::printf("FAIL %s:%d: ", __FILE__, __LINE__); \
               std::printf(__VA_ARGS__); std::printf("\n"); }              \
    } while (0)

static bool near(double a, double b, double tol) { return std::fabs(a - b) <= tol; }

// ---------------------------------------------------------------------------------------------
static void test_se2() {
    SE2 a(1, 2, 0.5), b(-0.3, 0.7, -1.2);
    SE2 c = a * b, back = a.inverse() * c;
    CHECK(near(back.x, b.x, 1e-12) && near(back.y, b.y, 1e-12) && near(back.theta, b.theta, 1e-12), "SE2 compose/inverse");
    SE2 id = a * a.inverse();
    CHECK(near(id.x, 0, 1e-12) && near(id.y, 0, 1e-12) && near(id.theta, 0, 1e-12), "SE2 a*a^-1 = I");
    Vec2 p(0.4, -0.2);
    Vec2 q = a.inverse() * (a * p);
    CHECK(near(q.x, p.x, 1e-12) && near(q.y, p.y, 1e-12), "SE2 point round trip");
    CHECK(near(wrap_angle(3 * kPi), kPi, 1e-9) || near(wrap_angle(3 * kPi), -kPi, 1e-9), "wrap");
}

static void test_ground_projection() {
    Intrinsics K{300, 300, 160, 120, 320, 240};
    LevelCamera cam;
    cam.set(K, LevelCamera::gravity_from_pitch(0.35), 0.3);
    // A floor point 1 m ahead, 0.2 m left projects and back-projects to itself.
    double u, v;
    bool ok = cam.project(Vec3(1.0, 0.2, 0.0), u, v);
    Vec2 g;
    ok = ok && cam.ground(u, v, g);
    CHECK(ok && near(g.x, 1.0, 1e-9) && near(g.y, 0.2, 1e-9), "ground round trip (%.4f %.4f)", g.x, g.y);
    // Left in the level frame is image-left (smaller u).
    double u2, v2;
    cam.project(Vec3(1.0, -0.2, 0.0), u2, v2);
    CHECK(u < u2, "left is image-left");
    // Points above the horizon do not hit the floor.
    CHECK(!cam.ground(160, 0, g), "sky misses the floor");
    // Rolled camera: gravity with an x component still round-trips.
    LevelCamera r;
    r.set(K, Vec3(0.15, 0.94, 0.3).normalized(), 0.25);
    r.project(Vec3(0.8, -0.1, 0), u, v);
    r.ground(u, v, g);
    CHECK(near(g.x, 0.8, 1e-9) && near(g.y, -0.1, 1e-9), "rolled camera round trip");
}

static void test_ransac() {
    Rng rng(7);
    SE2 truth(0.12, -0.03, 0.2);
    std::vector<GroundPair> pairs;
    for (int i = 0; i < 80; i++) {
        Vec2 cur(0.3 + 1.5 * rng.uniform01(), -0.8 + 1.6 * rng.uniform01());
        Vec2 prev = truth * cur;
        if (i % 4 == 0) prev = prev + Vec2(0.5 * rng.uniform01(), -0.4);  // outliers
        pairs.push_back({cur, prev, 0.02});
    }
    SE2 T;
    std::vector<int> inl;
    int n = ransac_se2(pairs, 200, rng, T, inl);
    CHECK(n >= 58 && n <= 62, "ransac inliers %d", n);
    CHECK(near(T.x, truth.x, 1e-6) && near(T.y, truth.y, 1e-6) && near(T.theta, truth.theta, 1e-6), "ransac estimate");
}

static void test_triangulate() {
    Intrinsics K{300, 300, 160, 120, 320, 240};
    LevelCamera c1, c2;
    c1.set(K, LevelCamera::gravity_from_pitch(0.2), 0.3);
    c2 = c1;
    SE2 T1(0, 0, 0), T2(0.1, 0.3, 0.1);  // sideways baseline: forward motion has no parallax ahead
    Vec3 P(1.5, 0.3, 0.2);  // a point 20 cm above the floor
    auto proj = [&](const LevelCamera& c, const SE2& T, double& u, double& v) {
        Vec2 l = T.inverse() * Vec2(P.x, P.y);
        return c.project(Vec3(l.x, l.y, P.z), u, v);
    };
    double u1, v1, u2, v2;
    proj(c1, T1, u1, v1);
    proj(c2, T2, u2, v2);
    Vec3 out;
    bool ok = triangulate(c1, T1, u1, v1, c2, T2, u2, v2, out);
    CHECK(ok && (out - P).norm() < 1e-6, "triangulate (%.3f %.3f %.3f)", out.x, out.y, out.z);
}

static void test_posegraph() {
    // A square loop with biased odometry; a loop closure must pull the end back to the start.
    PoseGraph g;
    SE2 step(1.0, 0, kPi / 2), biased(1.05, 0.02, kPi / 2 + 0.05);
    g.nodes.push_back(SE2());
    for (int i = 0; i < 4; i++) {
        g.nodes.push_back(g.nodes.back() * biased);
        g.edges.push_back({i, i + 1, biased, {100, 100, 400}, false});
    }
    double before = std::hypot(g.nodes[4].x, g.nodes[4].y);
    g.edges.push_back({0, 4, SE2(0, 0, 0), {10000, 10000, 10000}, true});
    g.optimize(20);
    double after = std::hypot(g.nodes[4].x, g.nodes[4].y);
    CHECK(before > 0.1 && after < 0.02, "loop closure %.3f -> %.3f", before, after);
    (void)step;
}

static void test_grid() {
    OccupancyGrid g;
    CHECK(g.state(3, 4) == CELL_UNKNOWN, "unknown by default (never free)");
    g.ray(Vec2(0.01, 0.01), Vec2(1.0, 0.01), true, 1, SRC_FLOOR);
    CHECK(g.state(5, 0) == CELL_UNKNOWN, "one free observation is not enough to call it free");
    g.ray(Vec2(0.01, 0.01), Vec2(1.0, 0.01), true, 2, SRC_FLOOR);
    CHECK(g.state(5, 0) == CELL_FREE, "free after repeated evidence");
    CHECK(g.state(20, 0) == CELL_OCC, "hit cell occupied");
    CHECK(g.state(25, 0) == CELL_UNKNOWN, "beyond the hit stays unknown");
    CHECK(g.state(5, 3) == CELL_UNKNOWN, "beside the ray stays unknown");
    // Negative coordinates cross tile boundaries correctly.
    g.ray(Vec2(-0.01, -0.01), Vec2(-2.0, -1.0), false, 3, SRC_DEPTH);
    g.ray(Vec2(-0.01, -0.01), Vec2(-2.0, -1.0), false, 4, SRC_DEPTH);
    CHECK(g.state(-20, -10) == CELL_FREE, "negative tiles");
    auto d = g.take_dirty();
    CHECK(d.size() >= 3, "dirty tiles %zu", d.size());
    CHECK(g.take_dirty().empty(), "dirty cleared");
    int x0, y0, x1, y1;
    CHECK(g.bounds(x0, y0, x1, y1) && x0 <= -40 && x1 >= 20, "bounds");
}

static void free_box(OccupancyGrid& g, double x0, double y0, double x1, double y1) {
    for (double y = y0; y <= y1; y += 0.025)
        for (double x = x0; x <= x1; x += 0.025)
            for (int k = 0; k < 3; k++) g.add(g.world_to_cell(x), g.world_to_cell(y), g.p.l_free, 1, SRC_FLOOR);
}

static void test_planner() {
    OccupancyGrid g;
    free_box(g, -0.5, -1.0, 3.0, 1.0);
    // A wall across x = 1.2 with a gap near y = +0.6.
    for (double y = -1.0; y <= 1.0; y += 0.025) {
        if (y > 0.35 && y < 0.9) continue;
        for (int k = 0; k < 4; k++) g.add(g.world_to_cell(1.2), g.world_to_cell(y), g.p.l_occ, 1, SRC_FLOOR);
    }
    Navigator nav;
    nav.robot.radius = 0.1;
    Costmap cm;
    SE2 pose(0, 0, 0);
    Vec2 goal(2.5, 0);
    nav.build_costmap(g, {}, pose, &goal, cm);
    std::vector<Vec2> path;
    bool ok = nav.plan(cm, Vec2(0, 0), goal, path);
    CHECK(ok, "path through the gap");
    bool through_gap = false, collides = false;
    for (auto& p : path) {
        if (std::fabs(p.x - 1.2) < 0.05 && p.y > 0.35 && p.y < 0.9) through_gap = true;
        if (std::fabs(p.x - 1.2) < 0.1 && (p.y < 0.35 || p.y > 0.9)) collides = true;
    }
    CHECK(through_gap && !collides, "route uses the gap, keeps clearance");
    // Close the gap: no path, and the planner must not cut through unknown space either.
    for (double y = 0.35; y <= 0.9; y += 0.025)
        for (int k = 0; k < 4; k++) g.add(g.world_to_cell(1.2), g.world_to_cell(y), g.p.l_occ, 1, SRC_FLOOR);
    nav.build_costmap(g, {}, pose, &goal, cm);
    CHECK(!nav.plan(cm, Vec2(0, 0), goal, path), "blocked corridor: no path");
    // Goal in unknown space is refused.
    Vec2 unknown_goal(6.0, 6.0);
    nav.build_costmap(g, {}, pose, &unknown_goal, cm);
    CHECK(!nav.plan(cm, Vec2(0, 0), unknown_goal, path), "never plan into unknown");
}

static void test_explore_and_safety() {
    OccupancyGrid g;
    free_box(g, -0.4, -0.4, 0.6, 0.4);  // a small known patch: frontiers all around
    Navigator nav;
    nav.robot.radius = 0.08;
    nav.set_goal(GOAL_EXPLORE, Vec2(), "explore");
    NavOutput out;
    // Tracking lost -> controlled stop, whatever the goal.
    nav.tick(1000000000, SE2(), false, true, 1e9, g, {}, 0.1, out);
    CHECK(out.v == 0 && out.w == 0 && out.status == PX_NAV_UNSAFE, "stop when pose is not tracking");
    nav.tick(1100000000, SE2(), true, false, 1e9, g, {}, 0.1, out);
    CHECK(out.v == 0 && out.w == 0 && out.status == PX_NAV_UNSAFE, "stop when perception is stale");
    // Look-around spin first, then a frontier path.
    int64_t t = 1200000000;
    double turned = 0;
    for (int i = 0; i < 200 && nav.path.empty(); i++, t += 100000000) {
        nav.tick(t, SE2(0, 0, turned), true, true, 1e9, g, {}, 0.1, out);
        turned += out.w * 0.1;
        CHECK(out.v == 0 || !nav.path.empty(), "no forward motion while looking around");
    }
    CHECK(!nav.path.empty() && !nav.frontiers.empty(), "frontier chosen after the look-around");
    // An obstacle seen right ahead stops forward motion.
    nav.tick(t, SE2(0, 0, 0), true, true, 0.1, g, {}, 0.1, out);
    CHECK(out.v <= 0.0 + 1e-9, "obstacle ahead: no forward motion (v=%.3f)", out.v);
}

static void test_json() {
    Json j;
    CHECK(Json::parse("{\"a\": 1.5, \"b\": {\"c\": \"x\\\"y\"}, \"d\": [1, true, null]}", j), "parse");
    CHECK(near(j.number("a", 0), 1.5, 1e-12) && j.get("b")->string("c", "") == "x\"y" && j.get("d")->arr.size() == 3, "values");
    CHECK(!Json::parse("{\"a\": }", j), "reject bad json");
    JW w;
    w.obj().key("x").num(1).key("s").str("q\"").key("a").arr().num(1).num(2).end_arr().end_obj();
    CHECK(w.s == "{\"x\":1,\"s\":\"q\\\"\",\"a\":[1,2]}", "writer %s", w.s.c_str());
}

// ---- synthetic camera over a textured floor ---------------------------------------------------
static double hash2(int x, int y) {
    uint32_t h = (uint32_t)x * 374761393u + (uint32_t)y * 668265263u;
    h = (h ^ (h >> 13)) * 1274126177u;
    return ((h ^ (h >> 16)) & 0xffff) / 65535.0;
}
static double floor_tex(double x, double y) {  // smooth value noise, 3 cm blobs + 12 cm blobs
    auto vn = [](double x, double y, double s) {
        double fx = x / s, fy = y / s;
        int ix = (int)std::floor(fx), iy = (int)std::floor(fy);
        double tx = fx - ix, ty = fy - iy;
        tx = tx * tx * (3 - 2 * tx); ty = ty * ty * (3 - 2 * ty);
        double a = hash2(ix, iy), b = hash2(ix + 1, iy), c = hash2(ix, iy + 1), d = hash2(ix + 1, iy + 1);
        return a + (b - a) * tx + (c - a) * ty + (a - b - c + d) * tx * ty;
    };
    return 0.65 * vn(x, y, 0.03) + 0.35 * vn(x + 17, y - 5, 0.12);
}
static void render(const LevelCamera& cam, const SE2& pose, std::vector<uint8_t>& img) {
    int W = cam.K.width, H = cam.K.height;
    img.assign((size_t)W * H, 0);
    for (int v = 0; v < H; v++)
        for (int u = 0; u < W; u++) {
            Vec2 gl;
            double val = 0.85;  // "wall / sky": flat bright
            if (cam.ground(u + 0.5, v + 0.5, gl, 0.0, 50)) {
                Vec2 gw = pose * gl;
                val = 0.15 + 0.55 * floor_tex(gw.x, gw.y);
            }
            img[(size_t)v * W + u] = (uint8_t)std::lround(255 * std::min(1.0, std::max(0.0, val)));
        }
}

static void test_engine_synthetic() {
    const char* cfg = "{\"camera\":{\"height_m\":0.3,\"pitch_down_rad\":0.45},\"loop\":{\"enabled\":true},\"seed\":3}";
    px_engine* e = px_engine_create(cfg);
    CHECK(e != nullptr, "create");
    Intrinsics K{260, 260, 160, 120, 320, 240};
    LevelCamera cam;
    cam.set(K, LevelCamera::gravity_from_pitch(0.45), 0.3);
    std::vector<uint8_t> img;
    // Drive a 1 m x 0.6 m loop: forward, turn left, ... back to the start.
    std::vector<SE2> traj;
    SE2 p;
    auto go = [&](double dist, double turn, int n) {
        for (int i = 0; i < n; i++) { p = p * SE2(dist / n, 0, turn / n); traj.push_back(p); }
    };
    traj.push_back(p);
    for (int lap = 0; lap < 2; lap++) {
        go(1.0, 0, 40); go(0.0, kPi / 2, 30); go(0.6, 0, 24); go(0.0, kPi / 2, 30);
    }
    int64_t t = 1000000000;
    double max_err = 0;
    int tracked = 0;
    for (size_t i = 0; i < traj.size(); i++, t += 100000000) {
        render(cam, traj[i], img);
        px_frame f;
        std::memset(&f, 0, sizeof f);
        f.timestamp_ns = t;
        f.width = 320; f.height = 240;
        f.luma = img.data(); f.luma_stride = 320;
        f.fx = K.fx; f.fy = K.fy; f.cx = K.cx; f.cy = K.cy;
        Vec3 gr = LevelCamera::gravity_from_pitch(0.45);
        f.gravity_cam[0] = gr.x; f.gravity_cam[1] = gr.y; f.gravity_cam[2] = gr.z;
        f.has_gravity = 1;
        int st = px_engine_process_frame(e, &f);
        if (st == PX_TRACK_TRACKING) tracked++;
        Json pose;
        Json::parse(px_engine_get_json(e, "pose"), pose);
        double err = std::hypot(pose.number("x", 0) - traj[i].x, pose.number("y", 0) - traj[i].y);
        max_err = std::max(max_err, err);
    }
    Json st;
    Json::parse(px_engine_get_json(e, "status"), st);
    std::printf("  synthetic loop: %d/%zu tracked, max position error %.3f m, keyframes %d, loops %d, frame %.1f ms\n",
                tracked, traj.size(), max_err, (int)st.number("keyframes", 0), (int)st.number("loop_closures", 0),
                st.number("frame_ms_avg", 0));
    CHECK(tracked >= (int)traj.size() - 2, "tracked nearly every frame");
    CHECK(max_err < 0.10, "metric scale from the floor: max error %.3f m over a 6.4 m path", max_err);
    // The floor everywhere is free: the map must contain free cells around the path.
    px_grid_info gi;
    px_engine_get_grid(e, nullptr, 0, &gi);
    std::vector<uint8_t> cells((size_t)gi.width * gi.height);
    px_engine_get_grid(e, cells.data(), (int)cells.size(), &gi);
    int nfree = 0;
    for (auto c : cells) nfree += c == CELL_FREE;
    CHECK(nfree > 300, "free floor mapped (%d cells)", nfree);
    // Contract fields.
    Json pose;
    Json::parse(px_engine_get_json(e, "pose"), pose);
    const char* req[] = {"timestamp_ns", "clock_domain", "frame_id", "child_frame_id", "transform_se3", "covariance_6x6",
                         "tracking_state", "source_id", "calibration_id"};
    bool all = true;
    for (auto k : req) all = all && pose.get(k);
    CHECK(all && pose.get("covariance_6x6")->arr.size() == 36 && pose.get("transform_se3")->arr.size() == 16,
          "pose_estimate contract fields");
    Json delta;
    Json::parse(px_engine_get_json(e, "delta"), delta);
    CHECK(delta.get("tiles") && delta.get("tiles")->arr.size() > 0 && delta.get("previous_revision") && delta.get("next_revision"),
          "map_delta fields");
    Json delta2;
    Json::parse(px_engine_get_json(e, "delta"), delta2);
    CHECK(delta2.get("tiles")->arr.empty(), "second delta is empty");
    CHECK(px_engine_add_place(e, "start") == 0, "add place");
    CHECK(px_engine_set_goal(e, "{\"goal_type\":\"navigate_to_place\",\"place\":\"nowhere\"}") < 0, "unknown place refused");
    CHECK(px_engine_set_goal(e, "{\"goal_type\":\"navigate_to_place\",\"place\":\"start\"}") == 0, "known place accepted");

    // Save, reload, relocalise from a view near the start.
    std::string dir = (std::filesystem::temp_directory_path() / "px_world_test").string();
    CHECK(px_engine_save(e, dir.c_str()) == 0, "save");
    px_engine* e2 = px_engine_create(cfg);
    CHECK(px_engine_load(e2, dir.c_str()) == 0, "load");
    Json s2;
    Json::parse(px_engine_get_json(e2, "status"), s2);
    CHECK(s2.string("tracking_state", "") == "relocalizing", "relocalizing after load");
    SE2 view(0.3, 0.02, 0.05);
    int st2 = PX_TRACK_RELOCALIZING;
    for (int k = 0; k < 5 && st2 != PX_TRACK_TRACKING; k++) {
        render(cam, view, img);
        px_frame f;
        std::memset(&f, 0, sizeof f);
        f.timestamp_ns = t + k * 100000000LL;
        f.width = 320; f.height = 240; f.luma = img.data(); f.luma_stride = 320;
        f.fx = K.fx; f.fy = K.fy; f.cx = K.cx; f.cy = K.cy;
        st2 = px_engine_process_frame(e2, &f);
    }
    Json p2;
    Json::parse(px_engine_get_json(e2, "pose"), p2);
    double rerr = std::hypot(p2.number("x", 0) - view.x, p2.number("y", 0) - view.y);
    CHECK(st2 == PX_TRACK_TRACKING && rerr < 0.08, "relocalised in the saved world (err %.3f m)", rerr);
    Json pl;
    Json::parse(px_engine_get_json(e2, "places"), pl);
    CHECK(pl.get("places") && pl.get("places")->arr.size() == 1, "places persisted");
    px_engine_destroy(e2);
    px_engine_destroy(e);
    std::filesystem::remove_all(dir);
}

static void test_visual_attitude() {
    // A camera with no IMU, tilted 0.40 rad down and rolled 0.06 rad, in a room with vertically
    // striped walls; the config pitch is wrong (0.25). The vertical vanishing point must find the truth.
    Intrinsics K{260, 260, 160, 120, 320, 240};
    double pitch = 0.40, roll = 0.06;
    Vec3 g0 = LevelCamera::gravity_from_pitch(pitch);
    // apply roll about the optical axis
    Vec3 g(g0.x * std::cos(roll) - g0.y * std::sin(roll), g0.x * std::sin(roll) + g0.y * std::cos(roll), g0.z);
    LevelCamera cam;
    cam.set(K, g, 0.5);
    std::vector<uint8_t> img(320 * 240);
    // 3x3 supersampled (a real lens blurs; hard aliased edges bias near-vertical lines to vertical)
    for (int v = 0; v < 240; v++)
        for (int u = 0; u < 320; u++) {
            double acc = 0;
            for (int sy = 0; sy < 3; sy++)
                for (int sx = 0; sx < 3; sx++) {
                    double uu = u + (sx + 0.5) / 3, vv = v + (sy + 0.5) / 3;
                    Vec3 r = cam.ray_level(uu, vv);
                    double val = 0.5;
                    if (r.x > 1e-6) {
                        double t = 2.5 / r.x;                     // wall at x = 2.5 m
                        double z = 0.5 + r.z * t, y = r.y * t + 10;
                        if (z >= 0) val = (std::fmod(y * 4.0, 1.0) < 0.5) ? 0.8 : 0.25;  // vertical stripes
                        else val = 0.45;
                    }
                    acc += val;
                }
            img[(size_t)v * 320 + u] = (uint8_t)(255 * acc / 9);
        }
    px_engine* e = px_engine_create("{\"camera\":{\"height_m\":0.5,\"pitch_down_rad\":0.25}}");
    Json st;
    for (int k = 0; k < 15; k++) {
        px_frame f;
        std::memset(&f, 0, sizeof f);
        f.timestamp_ns = 1000000000LL + k * 66000000LL;
        f.width = 320; f.height = 240; f.luma = img.data(); f.luma_stride = 320;
        f.fx = K.fx; f.fy = K.fy; f.cx = K.cx; f.cy = K.cy;
        px_engine_process_frame(e, &f);
    }
    Json::parse(px_engine_get_json(e, "status"), st);
    double ep = st.number("camera_pitch_deg", 0), er = st.number("camera_roll_deg", 0);
    CHECK(st.string("attitude", "") != "config_pitch", "visual attitude used without an IMU");
    // measured accuracy of the no-IMU fallback at 320x240: ~2 deg (an IMU gives ~0.4 deg)
    CHECK(std::fabs(ep - pitch * 180 / kPi) < 2.5 && std::fabs(er - roll * 180 / kPi) < 1.5 && std::fabs(ep - 14.3) > 5.0,
          "pitch/roll from vertical edges: %.2f/%.2f deg (truth %.2f/%.2f)", ep, er, pitch * 180 / kPi, roll * 180 / kPi);
    px_engine_destroy(e);
}

int main() {
    test_visual_attitude();
    test_se2();
    test_ground_projection();
    test_ransac();
    test_triangulate();
    test_posegraph();
    test_grid();
    test_planner();
    test_explore_and_safety();
    test_json();
    test_engine_synthetic();
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
