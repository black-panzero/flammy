#include "nav.hpp"

#include <algorithm>
#include <cmath>
#include <queue>

#include "../include/px/px_perception.h"

namespace px {

void Navigator::set_goal(GoalType g, const Vec2& xy, const std::string& id) {
    goal = g;
    goal_xy = xy;
    goal_id = id;
    path.clear();
    visited_.clear();
    last_plan_ns_ = 0;
    spin_left_ = g == GOAL_EXPLORE ? 2 * kPi : 0;  // look around once before choosing a frontier
    status = g == GOAL_NONE || g == GOAL_STOP ? PX_NAV_IDLE : PX_NAV_DRIVING;
    reason = g == GOAL_EXPLORE ? "exploring" : g == GOAL_POSE ? "navigating" : "idle";
}

void Navigator::build_costmap(const OccupancyGrid& grid, const std::vector<std::pair<int, int>>& dyn, const SE2& pose,
                              const Vec2* extra, Costmap& cm) const {
    const double res = grid.p.resolution;
    int bx0, by0, bx1, by1;
    int rx = grid.world_to_cell(pose.x), ry = grid.world_to_cell(pose.y);
    if (!grid.bounds(bx0, by0, bx1, by1)) { bx0 = bx1 = rx; by0 = by1 = ry; }
    bx0 = std::min(bx0, rx); by0 = std::min(by0, ry); bx1 = std::max(bx1, rx); by1 = std::max(by1, ry);
    if (extra) {
        int gx = grid.world_to_cell(extra->x), gy = grid.world_to_cell(extra->y);
        bx0 = std::min(bx0, gx); by0 = std::min(by0, gy); bx1 = std::max(bx1, gx); by1 = std::max(by1, gy);
    }
    const int m = 4;
    cm.x0 = bx0 - m; cm.y0 = by0 - m;
    cm.w = bx1 - bx0 + 1 + 2 * m; cm.h = by1 - by0 + 1 + 2 * m;
    cm.res = res;
    const int W = cm.w, H = cm.h;
    std::vector<uint8_t> st((size_t)W * H);
    for (int y = 0; y < H; y++)
        for (int x = 0; x < W; x++) st[(size_t)y * W + x] = grid.state(cm.x0 + x, cm.y0 + y);
    for (auto& c : dyn)
        if (cm.inside(c.first, c.second)) st[(size_t)(c.second - cm.y0) * W + (c.first - cm.x0)] = CELL_DYNAMIC;

    // Chamfer distance (in cells) to the nearest lethal cell.
    const float INF = 1e9f;
    std::vector<float> d((size_t)W * H, INF);
    for (size_t i = 0; i < d.size(); i++)
        if (st[i] == CELL_OCC || st[i] == CELL_DYNAMIC) d[i] = 0;
    const float a = 1.f, b = 1.4142f;
    for (int y = 0; y < H; y++)
        for (int x = 0; x < W; x++) {
            float& v = d[(size_t)y * W + x];
            if (x > 0) v = std::min(v, d[(size_t)y * W + x - 1] + a);
            if (y > 0) {
                v = std::min(v, d[(size_t)(y - 1) * W + x] + a);
                if (x > 0) v = std::min(v, d[(size_t)(y - 1) * W + x - 1] + b);
                if (x < W - 1) v = std::min(v, d[(size_t)(y - 1) * W + x + 1] + b);
            }
        }
    for (int y = H - 1; y >= 0; y--)
        for (int x = W - 1; x >= 0; x--) {
            float& v = d[(size_t)y * W + x];
            if (x < W - 1) v = std::min(v, d[(size_t)y * W + x + 1] + a);
            if (y < H - 1) {
                v = std::min(v, d[(size_t)(y + 1) * W + x] + a);
                if (x < W - 1) v = std::min(v, d[(size_t)(y + 1) * W + x + 1] + b);
                if (x > 0) v = std::min(v, d[(size_t)(y + 1) * W + x - 1] + b);
            }
        }

    cm.cost.assign((size_t)W * H, -1.f);
    const double disc = robot.radius + 0.08;  // the robot stands here: its own footprint is free
    for (int y = 0; y < H; y++)
        for (int x = 0; x < W; x++) {
            size_t i = (size_t)y * W + x;
            double dist = d[i] * res;
            if (dist < robot.radius) continue;
            double wx = (cm.x0 + x + 0.5) * res, wy = (cm.y0 + y + 0.5) * res;
            bool own = std::hypot(wx - pose.x, wy - pose.y) < disc;
            if (st[i] != CELL_FREE && !own) continue;  // unknown is never traversable
            double f = std::max(0.0, (robot.inflation - dist) / robot.inflation);
            cm.cost[i] = (float)(1.0 + 12.0 * f * f);
        }
}

namespace {
struct QN {
    float f;
    int i;
    bool operator<(const QN& o) const { return f > o.f; }
};
const int DX[8] = {1, -1, 0, 0, 1, 1, -1, -1}, DY[8] = {0, 0, 1, -1, 1, -1, 1, -1};
const float DL[8] = {1, 1, 1, 1, 1.4142f, 1.4142f, 1.4142f, 1.4142f};

bool nearest_free(const Costmap& cm, int& cx, int& cy, int radius) {
    if (cm.at(cx, cy) >= 0) return true;
    int best = 1 << 30, bx = 0, by = 0;
    for (int dy = -radius; dy <= radius; dy++)
        for (int dx = -radius; dx <= radius; dx++)
            if (cm.at(cx + dx, cy + dy) >= 0 && dx * dx + dy * dy < best) { best = dx * dx + dy * dy; bx = cx + dx; by = cy + dy; }
    if (best == (1 << 30)) return false;
    cx = bx; cy = by;
    return true;
}

void backtrack(const Costmap& cm, const std::vector<int>& parent, int goal_i, std::vector<Vec2>& out) {
    out.clear();
    for (int i = goal_i; i >= 0; i = parent[i]) {
        int x = i % cm.w, y = i / cm.w;
        out.push_back({(cm.x0 + x + 0.5) * cm.res, (cm.y0 + y + 0.5) * cm.res});
    }
    std::reverse(out.begin(), out.end());
}
}  // namespace

bool Navigator::plan(const Costmap& cm, const Vec2& from, const Vec2& to, std::vector<Vec2>& out) const {
    int sx = (int)std::floor(from.x / cm.res), sy = (int)std::floor(from.y / cm.res);
    int gx = (int)std::floor(to.x / cm.res), gy = (int)std::floor(to.y / cm.res);
    if (!nearest_free(cm, sx, sy, 4) || !nearest_free(cm, gx, gy, (int)std::ceil(0.3 / cm.res))) return false;
    const int W = cm.w, N = cm.w * cm.h;
    std::vector<float> g(N, 1e30f);
    std::vector<int> parent(N, -1);
    std::vector<uint8_t> closed(N, 0);
    int s = (sy - cm.y0) * W + (sx - cm.x0), t = (gy - cm.y0) * W + (gx - cm.x0);
    auto hfun = [&](int i) {
        float dx = std::fabs((float)(i % W - (gx - cm.x0))), dy = std::fabs((float)(i / W - (gy - cm.y0)));
        return std::max(dx, dy) + 0.4142f * std::min(dx, dy);
    };
    std::priority_queue<QN> q;
    g[s] = 0;
    q.push({hfun(s), s});
    while (!q.empty()) {
        int i = q.top().i;
        q.pop();
        if (closed[i]) continue;
        closed[i] = 1;
        if (i == t) { backtrack(cm, parent, t, out); return true; }
        int x = i % W, y = i / W;
        for (int k = 0; k < 8; k++) {
            int nx = x + DX[k], ny = y + DY[k];
            if (nx < 0 || ny < 0 || nx >= W || ny >= cm.h) continue;
            int j = ny * W + nx;
            float c = cm.cost[j];
            if (c < 0 || closed[j]) continue;
            float ng = g[i] + DL[k] * c;
            if (ng < g[j]) { g[j] = ng; parent[j] = i; q.push({ng + hfun(j), j}); }
        }
    }
    return false;
}

bool Navigator::explore_target(const OccupancyGrid& grid, const Costmap& cm, const Vec2& from, std::vector<Vec2>& out) {
    frontiers.clear();
    int sx = (int)std::floor(from.x / cm.res), sy = (int)std::floor(from.y / cm.res);
    if (!nearest_free(cm, sx, sy, 4)) return false;
    const int W = cm.w, H = cm.h, N = W * H;
    std::vector<float> g(N, 1e30f);
    std::vector<int> parent(N, -1);
    int s = (sy - cm.y0) * W + (sx - cm.x0);
    std::priority_queue<QN> q;
    g[s] = 0;
    q.push({0, s});
    while (!q.empty()) {
        QN n = q.top();
        q.pop();
        if (n.f > g[n.i]) continue;
        int x = n.i % W, y = n.i / W;
        for (int k = 0; k < 8; k++) {
            int nx = x + DX[k], ny = y + DY[k];
            if (nx < 0 || ny < 0 || nx >= W || ny >= H) continue;
            int j = ny * W + nx;
            float c = cm.cost[j];
            if (c < 0) continue;
            float ng = g[n.i] + DL[k] * c;
            if (ng < g[j]) { g[j] = ng; parent[j] = n.i; q.push({ng, j}); }
        }
    }
    // Frontier cells: free, reachable, next to unknown.
    std::vector<uint8_t> fr(N, 0);
    for (int y = 0; y < H; y++)
        for (int x = 0; x < W; x++) {
            int i = y * W + x;
            if (g[i] >= 1e29f) continue;
            int cx = cm.x0 + x, cy = cm.y0 + y;
            if (grid.state(cx, cy) != CELL_FREE) continue;
            if (grid.state(cx + 1, cy) == CELL_UNKNOWN || grid.state(cx - 1, cy) == CELL_UNKNOWN ||
                grid.state(cx, cy + 1) == CELL_UNKNOWN || grid.state(cx, cy - 1) == CELL_UNKNOWN)
                fr[i] = 1;
        }
    // Cluster (8-connected) and rank: shortest path, bigger frontiers preferred.
    int best_i = -1;
    float best_score = 1e30f;
    std::vector<int> stack;
    for (int i0 = 0; i0 < N; i0++) {
        if (fr[i0] != 1) continue;
        stack.assign(1, i0);
        fr[i0] = 2;
        int count = 0, near_i = i0;
        double sx_ = 0, sy_ = 0;
        while (!stack.empty()) {
            int i = stack.back();
            stack.pop_back();
            count++;
            sx_ += i % W; sy_ += i / W;
            if (g[i] < g[near_i]) near_i = i;
            for (int k = 0; k < 8; k++) {
                int nx = i % W + DX[k], ny = i / W + DY[k];
                if (nx < 0 || ny < 0 || nx >= W || ny >= H) continue;
                int j = ny * W + nx;
                if (fr[j] == 1) { fr[j] = 2; stack.push_back(j); }
            }
        }
        if (count < 4) continue;
        Vec2 c((cm.x0 + sx_ / count + 0.5) * cm.res, (cm.y0 + sy_ / count + 0.5) * cm.res);
        frontiers.push_back(c);
        Vec2 tgt((cm.x0 + near_i % W + 0.5) * cm.res, (cm.y0 + near_i / W + 0.5) * cm.res);
        bool seen = false;
        for (auto& v : visited_) if ((v - tgt).norm() < 0.35) seen = true;
        if (seen) continue;
        float score = g[near_i] * (float)cm.res - 0.02f * count * (float)cm.res * 10.f;
        if (score < best_score) { best_score = score; best_i = near_i; }
    }
    if (best_i < 0) return false;
    backtrack(cm, parent, best_i, out);
    return true;
}

void Navigator::tick(int64_t now_ns, const SE2& pose, bool pose_ok, bool perception_ok, double nearest_ahead,
                     const OccupancyGrid& grid, const std::vector<std::pair<int, int>>& dyn, double dt, NavOutput& out) {
    out = NavOutput();
    auto stop = [&](int st, const char* why) {
        status = st;
        reason = why;
        v_prev_ = w_prev_ = 0;
        out.v = out.w = 0;
        out.status = st;
        out.reason = why;
    };
    if (goal == GOAL_NONE || goal == GOAL_STOP) return stop(PX_NAV_IDLE, "idle");
    if (!pose_ok) return stop(PX_NAV_UNSAFE, "pose not tracking");
    if (!perception_ok) return stop(PX_NAV_UNSAFE, "perception stale");
    dt = std::min(0.5, std::max(1e-3, dt));

    double v = 0, w = 0;
    if (spin_left_ > 0) {
        // Look around in place: the camera only sees ahead, so turning maps the surroundings.
        w = robot.max_w * 0.5;
        spin_left_ -= std::fabs(w_prev_) * dt;
        status = PX_NAV_DRIVING;
        reason = "looking around";
    } else {
        Costmap cm;
        Vec2 here(pose.x, pose.y);
        bool need_plan = path.empty() || now_ns - last_plan_ns_ > 1500000000LL;
        // Path ahead still clear?
        if (!need_plan) {
            build_costmap(grid, dyn, pose, goal == GOAL_POSE ? &goal_xy : nullptr, cm);
            double run = 0;
            for (size_t k = 1; k < path.size() && run < 0.6; k++) {
                run += (path[k] - path[k - 1]).norm();
                if ((path[k] - here).norm() < robot.radius) continue;
                if (cm.at((int)std::floor(path[k].x / cm.res), (int)std::floor(path[k].y / cm.res)) < 0) { need_plan = true; break; }
            }
        }
        if (need_plan) {
            if (cm.cost.empty()) build_costmap(grid, dyn, pose, goal == GOAL_POSE ? &goal_xy : nullptr, cm);
            last_plan_ns_ = now_ns;
            bool ok;
            if (goal == GOAL_POSE) ok = plan(cm, here, goal_xy, path);
            else ok = explore_target(grid, cm, here, path);
            if (!ok) {
                path.clear();
                if (goal == GOAL_EXPLORE) {
                    if (frontiers.empty() || ++stuck_ticks_ > 3) { goal = GOAL_NONE; return stop(PX_NAV_EXPLORED, "no reachable frontier left"); }
                    return stop(PX_NAV_NO_PATH, "frontiers seen, none reachable yet");
                }
                return stop(PX_NAV_NO_PATH, "no safe path to goal");
            }
            stuck_ticks_ = 0;
        }
        Vec2 end = path.back();
        double dist_end = (end - here).norm();
        if (dist_end < robot.goal_tolerance || path.size() < 2) {
            if (goal == GOAL_POSE) { goal = GOAL_NONE; path.clear(); return stop(PX_NAV_REACHED, "goal reached"); }
            visited_.push_back(end);
            path.clear();
            spin_left_ = 2 * kPi;  // arrived at a frontier: look around, then pick the next
            return stop(PX_NAV_DRIVING, "frontier reached");
        }
        // Pure pursuit on the lookahead point.
        size_t nearest = 0;
        double nd = 1e9;
        for (size_t k = 0; k < path.size(); k++) {
            double d = (path[k] - here).norm();
            if (d < nd) { nd = d; nearest = k; }
        }
        Vec2 target = path.back();
        for (size_t k = nearest; k < path.size(); k++)
            if ((path[k] - here).norm() >= robot.lookahead) { target = path[k]; break; }
        Vec2 rel = target - here;
        double c = std::cos(pose.theta), s = std::sin(pose.theta);
        double lx = c * rel.x + s * rel.y, ly = -s * rel.x + c * rel.y;
        double alpha = std::atan2(ly, lx);
        if (std::fabs(alpha) > 0.6) {
            w = std::copysign(std::min(robot.max_w, 1.5 * std::fabs(alpha)), alpha);
        } else {
            double L = std::max(0.05, std::hypot(lx, ly));
            v = robot.max_v * std::cos(alpha) * std::min(1.0, dist_end / 0.4 + 0.3);
            w = 2.0 * v * std::sin(alpha) / L;
            w = std::max(-robot.max_w, std::min(robot.max_w, w));
        }
        if (v > 0 && nearest_ahead < robot.stop_distance) {
            path.clear();  // replan next tick around what the camera sees now
            v = 0;
            status = PX_NAV_BLOCKED;
            reason = "obstacle ahead";
        } else {
            status = PX_NAV_DRIVING;
            reason = goal == GOAL_EXPLORE ? "exploring" : "navigating";
        }
    }
    // Acceleration limits (a balancing robot must not lunge).
    double dv = robot.accel * dt, dw = robot.w_accel * dt;
    v = std::max(v_prev_ - dv, std::min(v_prev_ + dv, v));
    w = std::max(w_prev_ - dw, std::min(w_prev_ + dw, w));
    v_prev_ = v;
    w_prev_ = w;
    out.v = v;
    out.w = w;
    out.status = status;
    out.reason = reason;
}

}  // namespace px
