#include "grid.hpp"

#include <algorithm>
#include <cmath>

namespace px {

static inline int floordiv(int a, int b) { return a >= 0 ? a / b : -((-a + b - 1) / b); }

Tile* OccupancyGrid::tile_for(int cx, int cy, bool create) {
    int tx = floordiv(cx, kTile), ty = floordiv(cy, kTile);
    int64_t k = key(tx, ty);
    auto it = tiles_.find(k);
    if (it != tiles_.end()) return &it->second;
    if (!create) return nullptr;
    return &tiles_[k];
}

float OccupancyGrid::get(int cx, int cy) const {
    int tx = floordiv(cx, kTile), ty = floordiv(cy, kTile);
    auto it = tiles_.find(key(tx, ty));
    if (it == tiles_.end()) return 0.f;
    return it->second.lo[(cy - ty * kTile) * kTile + (cx - tx * kTile)];
}

CellState OccupancyGrid::state(int cx, int cy) const {
    float l = get(cx, cy);
    if (l > p.occ_above) return CELL_OCC;
    if (l < p.free_below) return CELL_FREE;
    return CELL_UNKNOWN;
}

void OccupancyGrid::add(int cx, int cy, float delta, int64_t t_ns, uint32_t src) {
    Tile* t = tile_for(cx, cy, true);
    int tx = floordiv(cx, kTile), ty = floordiv(cy, kTile);
    float& l = t->lo[(cy - ty * kTile) * kTile + (cx - tx * kTile)];
    l = std::min(p.l_max, std::max(p.l_min, l + delta));
    t->last_observed_ns = std::max(t->last_observed_ns, t_ns);
    t->sources |= src;
    t->revision = revision + 1;
    dirty_.insert(key(tx, ty));
}

void OccupancyGrid::ray(const Vec2& o, const Vec2& e, bool hit, int64_t t_ns, uint32_t src) {
    int x0 = world_to_cell(o.x), y0 = world_to_cell(o.y);
    int x1 = world_to_cell(e.x), y1 = world_to_cell(e.y);
    int dx = std::abs(x1 - x0), dy = -std::abs(y1 - y0);
    int sx = x0 < x1 ? 1 : -1, sy = y0 < y1 ? 1 : -1;
    int err = dx + dy;
    int x = x0, y = y0;
    int guard = 0;
    while (!(x == x1 && y == y1) && guard++ < 4096) {
        add(x, y, p.l_free, t_ns, src);
        int e2 = 2 * err;
        if (e2 >= dy) { err += dy; x += sx; }
        if (e2 <= dx) { err += dx; y += sy; }
    }
    if (hit) add(x1, y1, p.l_occ, t_ns, src);
    else add(x1, y1, p.l_free, t_ns, src);
}

void OccupancyGrid::point(const Vec2& e, float weight, int64_t t_ns, uint32_t src) {
    add(world_to_cell(e.x), world_to_cell(e.y), p.l_occ * weight, t_ns, src);
}

bool OccupancyGrid::bounds(int& cx0, int& cy0, int& cx1, int& cy1) const {
    if (tiles_.empty()) return false;
    int tx0 = 1 << 30, ty0 = 1 << 30, tx1 = -(1 << 30), ty1 = -(1 << 30);
    for (auto& kv : tiles_) {
        int tx = key_x(kv.first), ty = key_y(kv.first);
        tx0 = std::min(tx0, tx); ty0 = std::min(ty0, ty);
        tx1 = std::max(tx1, tx); ty1 = std::max(ty1, ty);
    }
    cx0 = tx0 * kTile; cy0 = ty0 * kTile;
    cx1 = tx1 * kTile + kTile - 1; cy1 = ty1 * kTile + kTile - 1;
    return true;
}

std::vector<int64_t> OccupancyGrid::take_dirty() {
    std::vector<int64_t> out(dirty_.begin(), dirty_.end());
    dirty_.clear();
    return out;
}

void OccupancyGrid::mark_all_dirty() {
    for (auto& kv : tiles_) dirty_.insert(kv.first);
}

}  // namespace px
