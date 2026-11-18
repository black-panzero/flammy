// Occupancy layer of the world model: sparse 32x32 tiles of log-odds, unknown stays unknown
// (cells never observed have log-odds 0 and are reported as unknown, never as free).
// Each tile keeps provenance (which sources touched it), last observed time and its revision so
// Studio can rebuild the map from a snapshot plus deltas.
#pragma once
#include <cstdint>
#include <set>
#include <unordered_map>
#include <vector>

#include "pxmath.hpp"

namespace px {

enum SourceBit : uint32_t {
    SRC_FLOOR = 1u << 0,      // camera floor segmentation (heuristic or learned mask)
    SRC_LANDMARK = 1u << 1,   // triangulated feature points above the floor
    SRC_DEPTH = 1u << 2,      // depth image (LiDAR / RGB-D / learned / sim)
    SRC_EXTERNAL = 1u << 3,   // externally supplied observation
};

constexpr int kTile = 32;

struct Tile {
    float lo[kTile * kTile] = {0};
    int64_t last_observed_ns = 0;
    uint32_t sources = 0;
    int64_t revision = 0;
};

struct GridParams {
    double resolution = 0.05;
    float l_free = -0.4f, l_occ = 0.85f, l_min = -4.0f, l_max = 4.0f;
    float free_below = -0.5f, occ_above = 0.6f;
};

enum CellState : uint8_t { CELL_UNKNOWN = 0, CELL_FREE = 1, CELL_OCC = 2, CELL_DYNAMIC = 3 };

class OccupancyGrid {
public:
    GridParams p;
    int64_t revision = 0;

    static int64_t key(int tx, int ty) { return (int64_t)(((uint64_t)(uint32_t)tx << 32) | (uint32_t)ty); }
    static int key_x(int64_t k) { return (int32_t)(uint32_t)((uint64_t)k >> 32); }
    static int key_y(int64_t k) { return (int32_t)(uint32_t)((uint64_t)k & 0xffffffffu); }
    void clear() { tiles_.clear(); dirty_.clear(); }
    int world_to_cell(double v) const { return (int)std::floor(v / p.resolution); }

    float get(int cx, int cy) const;
    CellState state(int cx, int cy) const;
    void add(int cx, int cy, float delta, int64_t t_ns, uint32_t src);
    // Free along the ray from `o` to `e`; occupied at `e` when hit.
    void ray(const Vec2& o, const Vec2& e, bool hit, int64_t t_ns, uint32_t src);
    void point(const Vec2& e, float weight, int64_t t_ns, uint32_t src);
    void bump_revision() { revision++; }

    bool bounds(int& cx0, int& cy0, int& cx1, int& cy1) const;  // inclusive known cell bounds
    const std::unordered_map<int64_t, Tile>& tiles() const { return tiles_; }
    std::vector<int64_t> take_dirty();
    void mark_all_dirty();

private:
    Tile* tile_for(int cx, int cy, bool create);
    std::unordered_map<int64_t, Tile> tiles_;
    std::set<int64_t> dirty_;
};

}  // namespace px
