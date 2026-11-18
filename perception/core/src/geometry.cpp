#include "geometry.hpp"

#include <algorithm>

namespace px {

int ransac_se2(const std::vector<GroundPair>& pairs, int iterations, Rng& rng, SE2& best_T, std::vector<int>& inliers,
               double max_rot) {
    inliers.clear();
    const int n = (int)pairs.size();
    if (n < 3) return 0;
    std::vector<int> cur_in;
    int best = 0;
    double best_err = 1e18;
    for (int it = 0; it < iterations; it++) {
        int i = rng.uniform(n), j = rng.uniform(n);
        if (i == j) continue;
        Vec2 a = pairs[i].cur, b = pairs[j].cur, A = pairs[i].prev, B = pairs[j].prev;
        Vec2 d1 = b - a, d2 = B - A;
        double l1 = d1.norm(), l2 = d2.norm();
        if (l1 < 0.05 || std::fabs(l1 - l2) > pairs[i].tol + pairs[j].tol) continue;
        double th = wrap_angle(std::atan2(d2.y, d2.x) - std::atan2(d1.y, d1.x));
        if (std::fabs(th) > max_rot) continue;
        double c = std::cos(th), s = std::sin(th);
        SE2 T(A.x - (c * a.x - s * a.y), A.y - (s * a.x + c * a.y), th);
        cur_in.clear();
        double err = 0;
        for (int k = 0; k < n; k++) {
            double e = (T * pairs[k].cur - pairs[k].prev).norm();
            if (e < pairs[k].tol) { cur_in.push_back(k); err += e / pairs[k].tol; }
        }
        if ((int)cur_in.size() > best || ((int)cur_in.size() == best && err < best_err)) {
            best = (int)cur_in.size();
            best_err = err;
            best_T = T;
            inliers = cur_in;
        }
    }
    if (best < 3) return best;
    // Two rounds of weighted least squares on the inliers (near points weigh more: they are precise).
    for (int round = 0; round < 2; round++) {
        std::vector<Vec2> src, dst;
        std::vector<double> w;
        for (int k : inliers) {
            src.push_back(pairs[k].cur);
            dst.push_back(pairs[k].prev);
            w.push_back(1.0 / (pairs[k].tol * pairs[k].tol));
        }
        SE2 T;
        if (!fit_se2(src.data(), dst.data(), w.data(), (int)src.size(), T)) break;
        best_T = T;
        std::vector<int> again;
        for (int k = 0; k < n; k++)
            if ((T * pairs[k].cur - pairs[k].prev).norm() < pairs[k].tol) again.push_back(k);
        if ((int)again.size() < 3) break;
        inliers.swap(again);
    }
    return (int)inliers.size();
}

SE2 fit_translation(const std::vector<GroundPair>& pairs, const std::vector<int>& idx, double theta) {
    double c = std::cos(theta), s = std::sin(theta), sw = 0, tx = 0, ty = 0;
    for (int k : idx) {
        const GroundPair& p = pairs[k];
        double w = 1.0 / (p.tol * p.tol);
        tx += w * (p.prev.x - (c * p.cur.x - s * p.cur.y));
        ty += w * (p.prev.y - (s * p.cur.x + c * p.cur.y));
        sw += w;
    }
    if (sw <= 0) return SE2(0, 0, theta);
    return SE2(tx / sw, ty / sw, theta);
}

bool triangulate(const LevelCamera& c1, const SE2& T1, double u1, double v1, const LevelCamera& c2, const SE2& T2,
                 double u2, double v2, Vec3& out, double min_parallax) {
    auto to_world = [](const SE2& T, const Vec3& r) {
        double c = std::cos(T.theta), s = std::sin(T.theta);
        return Vec3(c * r.x - s * r.y, s * r.x + c * r.y, r.z);
    };
    Vec3 r1 = to_world(T1, c1.ray_level(u1, v1)).normalized();
    Vec3 r2 = to_world(T2, c2.ray_level(u2, v2)).normalized();
    Vec3 o1(T1.x, T1.y, c1.height), o2(T2.x, T2.y, c2.height);
    double cosang = r1.dot(r2);
    if (cosang > std::cos(min_parallax)) return false;
    // Closest points of two lines o1 + a r1, o2 + b r2.
    Vec3 w0 = o1 - o2;
    double a = r1.dot(r1), b = r1.dot(r2), c = r2.dot(r2), d = r1.dot(w0), e = r2.dot(w0);
    double den = a * c - b * b;
    if (std::fabs(den) < 1e-9) return false;
    double s = (b * e - c * d) / den, t = (a * e - b * d) / den;
    if (s <= 0.05 || t <= 0.05) return false;
    Vec3 p1 = o1 + r1 * s, p2 = o2 + r2 * t;
    if ((p1 - p2).norm() > 0.05 + 0.02 * std::max(s, t)) return false;
    out = (p1 + p2) * 0.5;
    return true;
}

}  // namespace px
