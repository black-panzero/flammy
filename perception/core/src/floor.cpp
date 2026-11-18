#include "floor.hpp"

#include <algorithm>
#include <cmath>

namespace px {

void FloorDetector::detect(const ImageView& im, const uint8_t* chroma, int cstride, const uint8_t* mask, int mstride,
                           const LevelCamera& cam, FloorResult& out) {
    out.rays.clear();
    out.nearest_hit = 1e9;
    out.strip_blocked = false;
    const int cs = std::max(4, p.cell);
    const int gx = im.width / cs, gy = im.height / cs;
    out.floor_region.clear();
    if (gx < 4 || gy < 4) return;
    out.gx = gx; out.gy = gy; out.cell = cs;
    const int nf = chroma ? 4 : 2;

    // Cell features: mean luma, luma spread (texture), mean Cb, mean Cr; mask fraction.
    std::vector<float> feat((size_t)gx * gy * 4, 0.f);
    std::vector<uint8_t> valid((size_t)gx * gy, 0), maskfloor((size_t)gx * gy, 0);
    for (int cy = 0; cy < gy; cy++)
        for (int cx = 0; cx < gx; cx++) {
            size_t ci = (size_t)cy * gx + cx;
            Vec2 g;
            // A cell can only be floor when its centre ray hits the floor in range.
            valid[ci] = cam.ground((cx + 0.5) * cs, (cy + 0.5) * cs, g, 0.02, p.max_range + 1.0) ? 1 : 0;
            double s = 0, s2 = 0;
            for (int y = cy * cs; y < cy * cs + cs; y += 2) {
                const uint8_t* row = im.data + y * im.stride + cx * cs;
                for (int x = 0; x < cs; x += 2) { double v = row[x]; s += v; s2 += v * v; }
            }
            double n = (cs / 2) * (cs / 2);
            double mean = s / n;
            feat[ci * 4] = (float)mean;
            feat[ci * 4 + 1] = (float)std::sqrt(std::max(0.0, s2 / n - mean * mean));
            if (chroma) {
                double u = 0, v = 0; int k = 0;
                for (int y = cy * cs / 2; y < (cy * cs + cs) / 2; y++) {
                    const uint8_t* row = chroma + y * cstride + (cx * cs / 2) * 2;
                    for (int x = 0; x < cs / 2; x++) { u += row[x * 2]; v += row[x * 2 + 1]; k++; }
                }
                feat[ci * 4 + 2] = (float)(u / std::max(1, k));
                feat[ci * 4 + 3] = (float)(v / std::max(1, k));
            }
            if (mask) {
                int f = 0, t = 0;
                for (int y = cy * cs; y < cy * cs + cs; y += 2)
                    for (int x = cx * cs; x < cx * cs + cs; x += 2) { f += mask[y * mstride + x] > 0; t++; }
                maskfloor[ci] = f * 2 > t;
            }
        }

    const double tol[4] = {p.tol_y, p.tol_t, p.tol_c, p.tol_c};
    auto is_floor = [&](size_t ci) -> bool {
        if (!valid[ci]) return false;
        if (mask) return maskfloor[ci] != 0;
        for (int f = 0; f < nf; f++) {
            double d = std::fabs(feat[ci * 4 + f] - m_.mean[f]);
            if (d > std::max(p.k * std::sqrt(m_.var[f]), tol[f])) return false;
        }
        return true;
    };

    // Reference strip: learn / follow the floor model.
    if (!mask) {
        int x0 = (int)(gx * p.strip_from), x1 = std::max(x0 + 1, (int)(gx * p.strip_to));
        double sum[4] = {0}, sum2[4] = {0};
        int n = 0, agree = 0;
        for (int cy = gy - p.strip_rows; cy < gy; cy++)
            for (int cx = x0; cx < x1; cx++) {
                size_t ci = (size_t)cy * gx + cx;
                if (!valid[ci]) continue;
                n++;
                if (frames_ >= p.learn_frames && is_floor(ci)) agree++;
                for (int f = 0; f < nf; f++) { sum[f] += feat[ci * 4 + f]; sum2[f] += feat[ci * 4 + f] * feat[ci * 4 + f]; }
            }
        if (n > 0) {
            bool learning = frames_ < p.learn_frames;
            out.strip_blocked = !learning && agree * 2 < n;
            if (learning || !out.strip_blocked) {
                double a = learning ? 1.0 / (frames_ + 1) : p.adapt;
                for (int f = 0; f < nf; f++) {
                    double mean = sum[f] / n, var = std::max(1.0, sum2[f] / n - mean * mean);
                    m_.mean[f] += a * (mean - m_.mean[f]);
                    m_.var[f] += a * (var - m_.var[f]);
                }
                frames_++;
            }
        }
        out.model_ready = frames_ >= p.learn_frames;
        if (!out.model_ready) return;
    } else {
        out.model_ready = true;
    }

    // Columns: follow the floor up from the bottom; tolerate a single odd cell (floor joints, grout).
    for (int cx = 0; cx < gx; cx++) {
        int top_floor = gy;          // highest cell row (smallest index) still floor
        bool hit = false;
        int cy = gy - 1;
        while (cy >= 0) {
            size_t ci = (size_t)cy * gx + cx;
            if (!valid[ci]) break;  // horizon / beyond range: floor runs out of view, no obstacle
            if (is_floor(ci)) { top_floor = cy; cy--; continue; }
            if (cy - 1 >= 0 && valid[(size_t)(cy - 1) * gx + cx] && is_floor((size_t)(cy - 1) * gx + cx) &&
                cy - 2 >= 0 && is_floor((size_t)(cy - 2) * gx + cx)) { cy--; continue; }
            hit = true;
            break;
        }
        if (out.floor_region.empty()) out.floor_region.assign((size_t)gx * gy, 0);
        for (int r = std::max(0, top_floor); r < gy; r++) out.floor_region[(size_t)r * gx + cx] = 1;
        double u = (cx + 0.5) * cs;
        // Boundary on the floor: the top edge of the highest floor cell (or the image bottom).
        double vb = top_floor >= gy ? im.height - 1.0 : top_floor * (double)cs;
        Vec2 g;
        if (!cam.ground(u, vb, g, 0.02, 1e9)) {
            // Floor reaches the horizon: free to max range straight along this column.
            Vec3 r = cam.ray_level(u, vb);
            float ang = (float)std::atan2(r.y, r.x);
            out.rays.push_back({ang, (float)p.max_range, 0});
            continue;
        }
        double range = g.norm();
        float ang = (float)std::atan2(g.y, g.x);
        if (range > p.max_range) { out.rays.push_back({ang, (float)p.max_range, 0}); continue; }
        if (range < p.min_range) continue;
        out.rays.push_back({ang, (float)range, (uint8_t)(hit ? 1 : 0)});
        if (hit) out.nearest_hit = std::min(out.nearest_hit, range);
    }
}

}  // namespace px
