#include "features.hpp"

#include <algorithm>
#include <cmath>

#include "pxmath.hpp"

namespace px {

namespace {
constexpr int kBins = 32;
constexpr int kBorder = 22;      // BRIEF radius 13 rotated (<= 18.4) + 5x5 box (2) + margin
constexpr int kOrientR = 12;
const int kCircle[16][2] = {{0, -3}, {1, -3}, {2, -2}, {3, -1}, {3, 0}, {3, 1}, {2, 2}, {1, 3},
                            {0, 3}, {-1, 3}, {-2, 2}, {-3, 1}, {-3, 0}, {-3, -1}, {-2, -2}, {-1, -3}};

// FAST-9: 9 contiguous circle pixels all brighter than c+t or all darker than c-t.
// Any 9-arc of the 16-circle contains one of {0, 8} and one of {4, 12}: a cheap reject first,
// then a bitmask test for 9 consecutive set bits.
inline bool arc9(uint32_t m) {
    m |= m << 16;  // wrap around
    uint32_t r = m;
    for (int k = 1; k < 9; k++) r &= m >> k;
    return r != 0;
}

inline int fast_score(const ImageView& im, int x, int y, int t) {
    const uint8_t* p = im.data + y * im.stride + x;
    const int c = *p;
    const int s = im.stride;
    const int hi = c + t, lo = c - t;
    int v0 = p[-3 * s], v8 = p[3 * s], v4 = p[3], v12 = p[-3];
    bool bright = (v0 > hi || v8 > hi) && (v4 > hi || v12 > hi);
    bool dark = (v0 < lo || v8 < lo) && (v4 < lo || v12 < lo);
    if (!bright && !dark) return 0;
    uint32_t mb = 0, md = 0;
    int v[16];
    for (int i = 0; i < 16; i++) {
        v[i] = p[kCircle[i][1] * s + kCircle[i][0]];
        mb |= (uint32_t)(v[i] > hi) << i;
        md |= (uint32_t)(v[i] < lo) << i;
    }
    if (!(bright && arc9(mb)) && !(dark && arc9(md))) return 0;
    int score = 0;
    for (int k = 0; k < 16; k++) {
        int dd = std::abs(v[k] - c) - t;
        if (dd > 0) score += dd;
    }
    return score;
}
}  // namespace

FeatureExtractor::FeatureExtractor() {
    // ORB-like pattern: test pairs drawn from an isotropic Gaussian, clipped to radius 13.
    Rng rng(0x5eed0f0b5ull);
    std::vector<float> base(256 * 4);
    auto gauss = [&]() {
        double u1 = std::max(1e-12, rng.uniform01()), u2 = rng.uniform01();
        return std::sqrt(-2 * std::log(u1)) * std::cos(2 * kPi * u2) * (26.0 / 5.0);
    };
    for (int i = 0; i < 256; i++) {
        for (int k = 0; k < 2; k++) {
            double x, y;
            do { x = gauss(); y = gauss(); } while (x * x + y * y > 13.0 * 13.0);
            base[i * 4 + k * 2] = (float)x;
            base[i * 4 + k * 2 + 1] = (float)y;
        }
    }
    pattern_.resize(kBins * 256 * 4);
    for (int b = 0; b < kBins; b++) {
        double a = 2 * kPi * b / kBins, c = std::cos(a), s = std::sin(a);
        for (int i = 0; i < 256; i++)
            for (int k = 0; k < 2; k++) {
                double x = base[i * 4 + k * 2], y = base[i * 4 + k * 2 + 1];
                pattern_[(b * 256 + i) * 4 + k * 2] = (int16_t)std::lround(c * x - s * y);
                pattern_[(b * 256 + i) * 4 + k * 2 + 1] = (int16_t)std::lround(s * x + c * y);
            }
    }
}

void FeatureExtractor::integral(const ImageView& img) {
    sat_w_ = img.width + 1;
    sat_.assign((size_t)sat_w_ * (img.height + 1), 0);
    for (int y = 0; y < img.height; y++) {
        int32_t row = 0;
        const uint8_t* src = img.data + y * img.stride;
        int32_t* out = &sat_[(size_t)(y + 1) * sat_w_ + 1];
        const int32_t* above = &sat_[(size_t)y * sat_w_ + 1];
        for (int x = 0; x < img.width; x++) {
            row += src[x];
            out[x] = above[x] + row;
        }
    }
}

int FeatureExtractor::box(int x, int y) const {
    int x0 = x - 2, y0 = y - 2, x1 = x + 3, y1 = y + 3;
    return sat_[(size_t)y1 * sat_w_ + x1] - sat_[(size_t)y0 * sat_w_ + x1] - sat_[(size_t)y1 * sat_w_ + x0] +
           sat_[(size_t)y0 * sat_w_ + x0];
}

void FeatureExtractor::extract(const ImageView& img, const FeatureParams& p, std::vector<Keypoint>& kps,
                               std::vector<Descriptor>& descs) {
    kps.clear();
    descs.clear();
    if (img.width < 2 * kBorder + 8 || img.height < 2 * kBorder + 8) return;
    if (thr_ < p.min_fast_threshold || thr_ > p.fast_threshold * 2) thr_ = p.fast_threshold;

    const int W = img.width, H = img.height;
    std::vector<uint16_t> score((size_t)W * H, 0);
    for (int y = kBorder; y < H - kBorder; y++)
        for (int x = kBorder; x < W - kBorder; x++) {
            int s = fast_score(img, x, y, thr_);
            if (s) score[(size_t)y * W + x] = (uint16_t)std::min(s, 65535);
        }

    // 3x3 non-max suppression, then the best few per bucket.
    const int cw = std::max(8, p.cell);
    const int gx = (W + cw - 1) / cw, gy = (H + cw - 1) / cw;
    // Keep the best `per_cell` corners of each bucket in a small fixed array (no sorting).
    const int pc = std::max(1, std::min(8, p.per_cell));
    std::vector<Keypoint> cells((size_t)gx * gy * pc);
    std::vector<int> fill((size_t)gx * gy, 0);
    for (int y = kBorder; y < H - kBorder; y++)
        for (int x = kBorder; x < W - kBorder; x++) {
            uint16_t s = score[(size_t)y * W + x];
            if (!s) continue;
            bool mx = true;
            for (int dy = -1; dy <= 1 && mx; dy++)
                for (int dx = -1; dx <= 1; dx++) {
                    if (!dx && !dy) continue;
                    uint16_t o = score[(size_t)(y + dy) * W + x + dx];
                    if (o > s || (o == s && (dy < 0 || (dy == 0 && dx < 0)))) { mx = false; break; }
                }
            if (!mx) continue;
            size_t ci = (size_t)(y / cw) * gx + x / cw;
            Keypoint* c = &cells[ci * pc];
            int& n = fill[ci];
            int pos = n < pc ? n++ : pc - 1;
            if (pos == pc - 1 && n == pc && c[pos].score >= s) continue;
            while (pos > 0 && c[pos - 1].score < s) { c[pos] = c[pos - 1]; pos--; }
            c[pos].x = (float)x; c[pos].y = (float)y; c[pos].score = s; c[pos].angle = 0;
        }
    for (size_t ci = 0; ci < fill.size(); ci++)
        for (int i = 0; i < fill[ci]; i++) kps.push_back(cells[ci * pc + i]);
    if ((int)kps.size() > p.max_features) {
        std::nth_element(kps.begin(), kps.begin() + p.max_features, kps.end(),
                         [](const Keypoint& a, const Keypoint& b) { return a.score > b.score; });
        kps.resize(p.max_features);
    }

    // Adapt the threshold for the next frame: aim for ~60-100 % of the budget.
    int target = p.max_features * 6 / 10;
    if ((int)kps.size() < target / 2 && thr_ > p.min_fast_threshold) thr_ = std::max(p.min_fast_threshold, thr_ - 2);
    else if ((int)kps.size() >= p.max_features && thr_ < p.fast_threshold * 2) thr_ += 1;

    // Orientation (intensity centroid) and descriptors.
    integral(img);
    descs.resize(kps.size());
    for (size_t i = 0; i < kps.size(); i++) {
        Keypoint& k = kps[i];
        int x = (int)k.x, y = (int)k.y;
        double m10 = 0, m01 = 0;
        for (int dy = -kOrientR; dy <= kOrientR; dy++) {
            const uint8_t* row = img.data + (y + dy) * img.stride + x;
            int span = (int)std::sqrt((double)(kOrientR * kOrientR - dy * dy));
            for (int dx = -span; dx <= span; dx++) {
                int v = row[dx];
                m10 += dx * v;
                m01 += dy * v;
            }
        }
        k.angle = (float)std::atan2(m01, m10);
        int bin = (int)std::lround(k.angle / (2 * kPi) * kBins);
        bin = ((bin % kBins) + kBins) % kBins;
        const int16_t* pat = &pattern_[(size_t)bin * 256 * 4];
        Descriptor& d = descs[i];
        for (int b = 0; b < 256; b++) {
            int a = box(x + pat[b * 4], y + pat[b * 4 + 1]);
            int c = box(x + pat[b * 4 + 2], y + pat[b * 4 + 3]);
            if (a < c) d.d[b >> 6] |= (1ull << (b & 63));
        }
    }
}

void match_descriptors(const std::vector<Descriptor>& a, const std::vector<Descriptor>& b, int max_dist,
                       float ratio, std::vector<Match>& out) {
    out.clear();
    if (a.empty() || b.empty()) return;
    std::vector<int> best_ab(a.size(), -1), dist_ab(a.size(), 999);
    std::vector<int> best_ba(b.size(), -1), dist_ba(b.size(), 999);
    for (size_t i = 0; i < a.size(); i++) {
        int b1 = 999, b2 = 999, bi = -1;
        for (size_t j = 0; j < b.size(); j++) {
            int d = hamming(a[i], b[j]);
            if (d < b1) { b2 = b1; b1 = d; bi = (int)j; }
            else if (d < b2) b2 = d;
            if (d < dist_ba[j]) { dist_ba[j] = d; best_ba[j] = (int)i; }
        }
        if (bi >= 0 && b1 <= max_dist && b1 < ratio * b2) { best_ab[i] = bi; dist_ab[i] = b1; }
    }
    for (size_t i = 0; i < a.size(); i++) {
        int j = best_ab[i];
        if (j >= 0 && best_ba[j] == (int)i) out.push_back({(int)i, j, dist_ab[i]});
    }
}

}  // namespace px
