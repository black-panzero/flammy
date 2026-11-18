// Feature front end: FAST-9 corners, intensity-centroid orientation, rotated BRIEF (ORB-style)
// 256-bit descriptors, Hamming matching. Single scale, bucketed over the image so features spread
// across floor and walls. Written for 320x240-class luma images on a phone CPU.
#pragma once
#include <cstdint>
#include <vector>

namespace px {

struct ImageView {
    const uint8_t* data = nullptr;
    int width = 0, height = 0, stride = 0;
    uint8_t at(int x, int y) const { return data[y * stride + x]; }
};

struct Descriptor {
    uint64_t d[4] = {0, 0, 0, 0};
};

inline int hamming(const Descriptor& a, const Descriptor& b) {
    return __builtin_popcountll(a.d[0] ^ b.d[0]) + __builtin_popcountll(a.d[1] ^ b.d[1]) +
           __builtin_popcountll(a.d[2] ^ b.d[2]) + __builtin_popcountll(a.d[3] ^ b.d[3]);
}

struct Keypoint {
    float x = 0, y = 0;   // pixels
    float angle = 0;      // radians
    float score = 0;
};

struct FeatureParams {
    int fast_threshold = 18;
    int cell = 32;            // bucketing cell size, px
    int per_cell = 3;
    int max_features = 500;
    int min_fast_threshold = 7;  // adapt down on low-texture frames
};

class FeatureExtractor {
public:
    FeatureExtractor();
    // Detect + describe. Adapts the FAST threshold so texture-poor rooms still give features.
    void extract(const ImageView& img, const FeatureParams& p, std::vector<Keypoint>& kps,
                 std::vector<Descriptor>& descs);
    int last_threshold() const { return thr_; }

private:
    void integral(const ImageView& img);
    int box(int x, int y) const;  // 5x5 box sum centred at (x, y)
    std::vector<int32_t> sat_;
    int sat_w_ = 0;
    std::vector<int16_t> pattern_;  // [bins][256][4] rotated test pairs
    int thr_ = 18;
};

struct Match {
    int a, b;
    int dist;
};

// Mutual nearest neighbours with Lowe's ratio test. `max_dist` in bits (of 256).
void match_descriptors(const std::vector<Descriptor>& a, const std::vector<Descriptor>& b, int max_dist,
                       float ratio, std::vector<Match>& out);

}  // namespace px
