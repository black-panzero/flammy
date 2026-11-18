#include "attitude.hpp"

#include <algorithm>
#include <cmath>

namespace px {

namespace {
// Eigen-decomposition of a symmetric 3x3 (cyclic Jacobi). Returns the eigenvector of the smallest
// eigenvalue and the three eigenvalues sorted ascending.
Vec3 smallest_eigvec(double A[3][3], double ev[3]) {
    double V[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    for (int sweep = 0; sweep < 30; sweep++) {
        double off = std::fabs(A[0][1]) + std::fabs(A[0][2]) + std::fabs(A[1][2]);
        if (off < 1e-15) break;
        for (int p = 0; p < 2; p++)
            for (int q = p + 1; q < 3; q++) {
                if (std::fabs(A[p][q]) < 1e-18) continue;
                double th = 0.5 * std::atan2(2 * A[p][q], A[q][q] - A[p][p]);
                double c = std::cos(th), s = std::sin(th);
                for (int k = 0; k < 3; k++) {
                    double akp = A[k][p], akq = A[k][q];
                    A[k][p] = c * akp - s * akq;
                    A[k][q] = s * akp + c * akq;
                }
                for (int k = 0; k < 3; k++) {
                    double apk = A[p][k], aqk = A[q][k];
                    A[p][k] = c * apk - s * aqk;
                    A[q][k] = s * apk + c * aqk;
                }
                for (int k = 0; k < 3; k++) {
                    double vkp = V[k][p], vkq = V[k][q];
                    V[k][p] = c * vkp - s * vkq;
                    V[k][q] = s * vkp + c * vkq;
                }
            }
    }
    int idx[3] = {0, 1, 2};
    std::sort(idx, idx + 3, [&](int a, int b) { return A[a][a] < A[b][b]; });
    for (int i = 0; i < 3; i++) ev[i] = A[idx[i]][idx[i]];
    return Vec3(V[0][idx[0]], V[1][idx[0]], V[2][idx[0]]).normalized();
}
}  // namespace

AttitudeResult VisualAttitude::update(const ImageView& im, const Intrinsics& K, const Vec3& fallback) {
    AttitudeResult r;
    if (!init_) reset(fallback);
    r.gravity = g_;
    const int W = im.width, H = im.height;
    if (W < 32 || H < 32) return r;

    // Straight-edge pixels only: the structure tensor over a 7x7 window must be strongly
    // one-directional (texture blobs and floor grain are not), then each gives the unit normal of
    // its interpretation plane.
    static thread_local std::vector<float> gxx, gyy, gxy;
    const int W1 = W + 1;
    gxx.assign((size_t)W1 * (H + 1), 0.f);
    gyy.assign((size_t)W1 * (H + 1), 0.f);
    gxy.assign((size_t)W1 * (H + 1), 0.f);
    for (int y = 1; y < H - 1; y++) {
        const uint8_t* r0 = im.data + (y - 1) * im.stride;
        const uint8_t* r1 = im.data + y * im.stride;
        const uint8_t* r2 = im.data + (y + 1) * im.stride;
        float rxx = 0, ryy = 0, rxy = 0;
        for (int x = 0; x < W; x++) {
            float gx = 0, gy = 0;
            if (x > 0 && x < W - 1) {
                gx = (float)((r0[x + 1] + 2 * r1[x + 1] + r2[x + 1]) - (r0[x - 1] + 2 * r1[x - 1] + r2[x - 1]));
                gy = (float)((r2[x - 1] + 2 * r2[x] + r2[x + 1]) - (r0[x - 1] + 2 * r0[x] + r0[x + 1]));
            }
            rxx += gx * gx; ryy += gy * gy; rxy += gx * gy;
            size_t o = (size_t)(y + 1) * W1 + x + 1, a = (size_t)y * W1 + x + 1;
            gxx[o] = gxx[a] + rxx; gyy[o] = gyy[a] + ryy; gxy[o] = gxy[a] + rxy;
        }
    }
    auto box = [&](const std::vector<float>& I, int x0, int y0, int x1, int y1) {
        return I[(size_t)y1 * W1 + x1] - I[(size_t)y0 * W1 + x1] - I[(size_t)y1 * W1 + x0] + I[(size_t)y0 * W1 + x0];
    };
    struct E { Vec3 n; double w; };
    static thread_local std::vector<E> edges;
    edges.clear();
    const int R = 3;
    for (int y = R + 1; y < H - R - 1; y += 3)
        for (int x = R + 1; x < W - R - 1; x += 3) {
            double a = box(gxx, x - R, y - R, x + R + 1, y + R + 1);
            double b = box(gyy, x - R, y - R, x + R + 1, y + R + 1);
            double c = box(gxy, x - R, y - R, x + R + 1, y + R + 1);
            double tr = a + b;
            if (tr < 49.0 * 60 * 60) continue;                       // weak
            double disc = std::sqrt((a - b) * (a - b) + 4 * c * c);
            double coh = disc / tr;                                   // 1 = perfectly straight edge
            if (coh < 0.85) continue;
            // dominant gradient direction (normal to the edge)
            double ang = 0.5 * std::atan2(2 * c, a - b);
            double gx = std::cos(ang), gy = std::sin(ang);
            Vec3 n(K.fx * gx, K.fy * gy, gx * (K.cx - x) + gy * (K.cy - y));
            double nn = n.norm();
            if (nn < 1e-9) continue;
            edges.push_back({n * (1.0 / nn), coh * coh * std::sqrt(tr)});
        }
    if ((int)edges.size() < min_support) return r;

    // Robust fit around the previous estimate, tightening the gate.
    Vec3 d = g_;
    int support = 0;
    double ev[3] = {0, 0, 0};
    // Wide-to-narrow gates; the last passes are unweighted least squares around the CURRENT
    // estimate, so the previous frame's attitude does not bias the result.
    const double gates[7] = {gate, gate * 0.7, gate * 0.5, gate * 0.4, gate * 0.3, gate * 0.3, gate * 0.3};
    for (int pass = 0; pass < 7; pass++) {
        const double gt = gates[pass];
        const bool plain = pass >= 4;
        double A[3][3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}};
        support = 0;
        for (const E& e : edges) {
            double c = e.n.dot(d);
            if (std::fabs(c) > gt) continue;
            double w = plain ? e.w : e.w / (1.0 + (c / (0.3 * gt)) * (c / (0.3 * gt)));  // Cauchy first
            const double v[3] = {e.n.x, e.n.y, e.n.z};
            for (int i = 0; i < 3; i++)
                for (int j = 0; j < 3; j++) A[i][j] += w * v[i] * v[j];
            support++;
        }
        if (support < min_support) return r;
        Vec3 nd = smallest_eigvec(A, ev);
        if (nd.dot(d) < 0) nd = nd * -1.0;
        d = nd;
    }
    // Confidence: a clear null direction (smallest eigenvalue well below the next) and enough support.
    double gap = ev[1] > 0 ? 1.0 - std::min(1.0, 6.0 * ev[0] / ev[1]) : 0.0;
    double conf = std::max(0.0, gap) * std::min(1.0, support / 400.0);
    double jump = std::acos(std::max(-1.0, std::min(1.0, d.dot(g_))));
    // Physical limits for a camera carried upright or on a robot: tilt -30..80 deg (down = +),
    // roll within 45 deg, and no sudden jumps whatever the confidence (a strong horizontal
    // vanishing point, e.g. a checkered or tiled surface, must not capture the estimate).
    double pitch = std::asin(std::max(-1.0, std::min(1.0, d.z)));
    double roll = std::atan2(-d.x, d.y);
    bool plausible = d.y > 0.15 && pitch > -0.52 && pitch < 1.4 && std::fabs(roll) < 0.785;
    if (!plausible || jump > max_tilt_change || conf < 0.1) {
        r.support = support;
        r.confidence = conf;
        return r;
    }
    double a = 0.45 + 0.5 * conf;
    g_ = (g_ * (1.0 - a) + d * a).normalized();
    r.gravity = g_;
    r.confidence = conf;
    r.support = support;
    r.updated = true;
    return r;
}

}  // namespace px
