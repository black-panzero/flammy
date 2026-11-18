// Navigation over the world model: a robot-specific costmap (canonical occupancy + footprint
// inflation; unknown is never traversable), A* to a pose, frontier exploration (one Dijkstra from
// the robot ranks every reachable frontier), and a pure-pursuit follower that stops instead of
// guessing whenever pose, perception or the path ahead cannot be trusted.
#pragma once
#include <cstdint>
#include <string>
#include <vector>

#include "grid.hpp"

namespace px {

struct RobotProfile {
    std::string robot_id = "flamy_shell";
    double radius = 0.12;          // footprint circle, m
    double inflation = 0.25;       // cost falls off out to this distance from obstacles
    double max_v = 0.15, max_w = 1.0;
    double accel = 0.3, w_accel = 3.0;
    double stop_distance = 0.25;   // stop when an obstacle seen now is this close ahead
    double goal_tolerance = 0.15;
    double lookahead = 0.3;
    double reverse_sign = 1.0;     // -1 when the camera looks backward (screen-forward Flamy)
};

struct Costmap {
    int x0 = 0, y0 = 0, w = 0, h = 0;   // cell window (grid cell coords of (0,0))
    double res = 0.05;
    std::vector<float> cost;            // <0 = not traversable, else >= 1
    bool inside(int cx, int cy) const { return cx >= x0 && cy >= y0 && cx < x0 + w && cy < y0 + h; }
    float at(int cx, int cy) const { return inside(cx, cy) ? cost[(size_t)(cy - y0) * w + (cx - x0)] : -1.f; }
};

enum GoalType { GOAL_NONE = 0, GOAL_POSE, GOAL_EXPLORE, GOAL_STOP };

struct NavOutput {
    double v = 0, w = 0;
    int status = 0;
    std::string reason;
};

class Navigator {
public:
    RobotProfile robot;
    GoalType goal = GOAL_NONE;
    Vec2 goal_xy;
    std::string goal_id;
    std::vector<Vec2> path;
    std::vector<Vec2> frontiers;  // centroids of the current frontier clusters
    int status = 0;
    std::string reason = "idle";

    void set_goal(GoalType g, const Vec2& xy, const std::string& id);
    // pose: nav frame on the floor (camera forward), map frame. dyn: transient obstacle cells.
    void tick(int64_t now_ns, const SE2& pose, bool pose_ok, bool perception_ok, double nearest_ahead,
              const OccupancyGrid& grid, const std::vector<std::pair<int, int>>& dyn, double dt, NavOutput& out);
    void build_costmap(const OccupancyGrid& grid, const std::vector<std::pair<int, int>>& dyn, const SE2& pose,
                       const Vec2* extra, Costmap& cm) const;
    bool plan(const Costmap& cm, const Vec2& from, const Vec2& to, std::vector<Vec2>& out) const;
    bool explore_target(const OccupancyGrid& grid, const Costmap& cm, const Vec2& from, std::vector<Vec2>& out);

private:
    int64_t last_plan_ns_ = 0;
    double v_prev_ = 0, w_prev_ = 0;
    int stuck_ticks_ = 0;
    double spin_left_ = 0;            // radians of look-around still to turn
    std::vector<Vec2> visited_;       // frontier targets already reached (not chosen again)
};

}  // namespace px
