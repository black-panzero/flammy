// Small fixed-size math: no Eigen, so the core builds unchanged with Xcode, the NDK and g++.
#pragma once
#include <cmath>
#include <cstdint>

namespace px {

constexpr double kPi = 3.14159265358979323846;

inline double wrap_angle(double a) {
    while (a > kPi) a -= 2 * kPi;
    while (a < -kPi) a += 2 * kPi;
    return a;
}

struct Vec2 {
    double x = 0, y = 0;
    Vec2() = default;
    Vec2(double x_, double y_) : x(x_), y(y_) {}
    Vec2 operator+(const Vec2& o) const { return {x + o.x, y + o.y}; }
    Vec2 operator-(const Vec2& o) const { return {x - o.x, y - o.y}; }
    Vec2 operator*(double s) const { return {x * s, y * s}; }
    double dot(const Vec2& o) const { return x * o.x + y * o.y; }
    double norm() const { return std::sqrt(x * x + y * y); }
};

struct Vec3 {
    double x = 0, y = 0, z = 0;
    Vec3() = default;
    Vec3(double x_, double y_, double z_) : x(x_), y(y_), z(z_) {}
    Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
    Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
    Vec3 operator*(double s) const { return {x * s, y * s, z * s}; }
    double dot(const Vec3& o) const { return x * o.x + y * o.y + z * o.z; }
    Vec3 cross(const Vec3& o) const { return {y * o.z - z * o.y, z * o.x - x * o.z, x * o.y - y * o.x}; }
    double norm() const { return std::sqrt(x * x + y * y + z * z); }
    Vec3 normalized() const { double n = norm(); return n > 0 ? *this * (1.0 / n) : *this; }
};

// Row-major 3x3.
struct Mat3 {
    double m[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    static Mat3 rows(const Vec3& a, const Vec3& b, const Vec3& c) {
        Mat3 r;
        r.m[0] = a.x; r.m[1] = a.y; r.m[2] = a.z;
        r.m[3] = b.x; r.m[4] = b.y; r.m[5] = b.z;
        r.m[6] = c.x; r.m[7] = c.y; r.m[8] = c.z;
        return r;
    }
    Vec3 operator*(const Vec3& v) const {
        return {m[0] * v.x + m[1] * v.y + m[2] * v.z, m[3] * v.x + m[4] * v.y + m[5] * v.z,
                m[6] * v.x + m[7] * v.y + m[8] * v.z};
    }
    Mat3 operator*(const Mat3& o) const {
        Mat3 r;
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++) {
                double s = 0;
                for (int k = 0; k < 3; k++) s += m[i * 3 + k] * o.m[k * 3 + j];
                r.m[i * 3 + j] = s;
            }
        return r;
    }
    Mat3 transpose() const {
        Mat3 r;
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++) r.m[i * 3 + j] = m[j * 3 + i];
        return r;
    }
    Vec3 row(int i) const { return {m[i * 3], m[i * 3 + 1], m[i * 3 + 2]}; }
    Vec3 col(int j) const { return {m[j], m[3 + j], m[6 + j]}; }
};

// Planar rigid transform (the robot's pose on the floor): p_parent = R(theta) p_child + t.
struct SE2 {
    double x = 0, y = 0, theta = 0;
    SE2() = default;
    SE2(double x_, double y_, double t_) : x(x_), y(y_), theta(t_) {}
    SE2 operator*(const SE2& o) const {
        double c = std::cos(theta), s = std::sin(theta);
        return {x + c * o.x - s * o.y, y + s * o.x + c * o.y, wrap_angle(theta + o.theta)};
    }
    Vec2 operator*(const Vec2& p) const {
        double c = std::cos(theta), s = std::sin(theta);
        return {x + c * p.x - s * p.y, y + s * p.x + c * p.y};
    }
    SE2 inverse() const {
        double c = std::cos(theta), s = std::sin(theta);
        return {-c * x - s * y, s * x - c * y, wrap_angle(-theta)};
    }
};

// Base-level 2D least-squares rigid fit: find T with dst ≈ T * src (weighted Kabsch).
inline bool fit_se2(const Vec2* src, const Vec2* dst, const double* w, int n, SE2& out) {
    double sw = 0;
    Vec2 cs, cd;
    for (int i = 0; i < n; i++) {
        double wi = w ? w[i] : 1.0;
        sw += wi;
        cs = cs + src[i] * wi;
        cd = cd + dst[i] * wi;
    }
    if (sw <= 0 || n < 2) return false;
    cs = cs * (1.0 / sw);
    cd = cd * (1.0 / sw);
    double sxx = 0, sxy = 0;
    for (int i = 0; i < n; i++) {
        double wi = w ? w[i] : 1.0;
        Vec2 a = src[i] - cs, b = dst[i] - cd;
        sxx += wi * (a.x * b.x + a.y * b.y);
        sxy += wi * (a.x * b.y - a.y * b.x);
    }
    double th = std::atan2(sxy, sxx);
    double c = std::cos(th), s = std::sin(th);
    out = SE2(cd.x - (c * cs.x - s * cs.y), cd.y - (s * cs.x + c * cs.y), th);
    return true;
}

// Deterministic PRNG (xorshift64*): every run with the same seed is identical (replay determinism).
struct Rng {
    uint64_t s;
    explicit Rng(uint64_t seed = 0x9E3779B97F4A7C15ull) : s(seed ? seed : 1) {}
    uint64_t next() {
        s ^= s >> 12; s ^= s << 25; s ^= s >> 27;
        return s * 2685821657736338717ull;
    }
    int uniform(int n) { return (int)(next() % (uint64_t)n); }
    double uniform01() { return (next() >> 11) * (1.0 / 9007199254740992.0); }
};

}  // namespace px
