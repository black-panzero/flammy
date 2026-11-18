#include "posegraph.hpp"

#include <cmath>
#include <map>

namespace px {

namespace {
struct M3 { double a[9] = {0}; };

void error_and_jac(const SE2& xi, const SE2& xj, const SE2& z, double e[3], double A[9], double B[9]) {
    double ci = std::cos(xi.theta), si = std::sin(xi.theta);
    double cz = std::cos(z.theta), sz = std::sin(z.theta);
    double dx = xj.x - xi.x, dy = xj.y - xi.y;
    // Ri^T (tj - ti)
    double px_ = ci * dx + si * dy, py_ = -si * dx + ci * dy;
    double ex = px_ - z.x, ey = py_ - z.y;
    e[0] = cz * ex + sz * ey;
    e[1] = -sz * ex + cz * ey;
    e[2] = wrap_angle(xj.theta - xi.theta - z.theta);
    // RzT * RiT
    double m00 = cz * ci - sz * si, m01 = cz * si + sz * ci;
    double m10 = -sz * ci - cz * si, m11 = -sz * si + cz * ci;
    // d(RiT)/dtheta * (tj - ti)
    double dpx = -si * dx + ci * dy, dpy = -ci * dx - si * dy;
    double d0 = cz * dpx + sz * dpy, d1 = -sz * dpx + cz * dpy;
    double a[9] = {-m00, -m01, d0, -m10, -m11, d1, 0, 0, -1};
    double b[9] = {m00, m01, 0, m10, m11, 0, 0, 0, 1};
    for (int k = 0; k < 9; k++) { A[k] = a[k]; B[k] = b[k]; }
}

// out += X^T diag(w) Y
void add_xtwy(double* out, const double* X, const double* w, const double* Y) {
    for (int r = 0; r < 3; r++)
        for (int c = 0; c < 3; c++) {
            double s = 0;
            for (int k = 0; k < 3; k++) s += X[k * 3 + r] * w[k] * Y[k * 3 + c];
            out[r * 3 + c] += s;
        }
}

bool inv3(const double* m, double* o) {
    double det = m[0] * (m[4] * m[8] - m[5] * m[7]) - m[1] * (m[3] * m[8] - m[5] * m[6]) + m[2] * (m[3] * m[7] - m[4] * m[6]);
    if (std::fabs(det) < 1e-15) return false;
    double id = 1.0 / det;
    o[0] = (m[4] * m[8] - m[5] * m[7]) * id; o[1] = (m[2] * m[7] - m[1] * m[8]) * id; o[2] = (m[1] * m[5] - m[2] * m[4]) * id;
    o[3] = (m[5] * m[6] - m[3] * m[8]) * id; o[4] = (m[0] * m[8] - m[2] * m[6]) * id; o[5] = (m[2] * m[3] - m[0] * m[5]) * id;
    o[6] = (m[3] * m[7] - m[4] * m[6]) * id; o[7] = (m[1] * m[6] - m[0] * m[7]) * id; o[8] = (m[0] * m[4] - m[1] * m[3]) * id;
    return true;
}
}  // namespace

double PoseGraph::chi2() const {
    double s = 0, e[3], A[9], B[9];
    for (const auto& ed : edges) {
        error_and_jac(nodes[ed.i], nodes[ed.j], ed.z, e, A, B);
        s += e[0] * e[0] * ed.info[0] + e[1] * e[1] * ed.info[1] + e[2] * e[2] * ed.info[2];
    }
    return s;
}

double PoseGraph::optimize(int iterations) {
    const int n = (int)nodes.size();
    if (n < 2 || edges.empty()) return chi2();
    for (int it = 0; it < iterations; it++) {
        std::map<std::pair<int, int>, M3> H;  // upper + diagonal blocks
        std::vector<double> b(3 * n, 0.0);
        double e[3], A[9], B[9];
        for (const auto& ed : edges) {
            error_and_jac(nodes[ed.i], nodes[ed.j], ed.z, e, A, B);
            const double* w = ed.info;
            add_xtwy(H[{ed.i, ed.i}].a, A, w, A);
            add_xtwy(H[{ed.j, ed.j}].a, B, w, B);
            if (ed.i < ed.j) add_xtwy(H[{ed.i, ed.j}].a, A, w, B);
            else add_xtwy(H[{ed.j, ed.i}].a, B, w, A);
            for (int r = 0; r < 3; r++) {
                double si = 0, sj = 0;
                for (int k = 0; k < 3; k++) { si += A[k * 3 + r] * w[k] * e[k]; sj += B[k * 3 + r] * w[k] * e[k]; }
                b[3 * ed.i + r] += si;
                b[3 * ed.j + r] += sj;
            }
        }
        // Gauge: hold node 0 (big diagonal), small damping elsewhere.
        for (int k = 0; k < 3; k++) H[{0, 0}].a[k * 4] += 1e9;
        for (int i = 0; i < n; i++) for (int k = 0; k < 3; k++) H[{i, i}].a[k * 4] += 1e-6;

        // Block-Jacobi preconditioner.
        std::vector<double> Pinv(9 * n, 0.0);
        for (int i = 0; i < n; i++) inv3(H[{i, i}].a, &Pinv[9 * i]);
        auto matvec = [&](const std::vector<double>& x, std::vector<double>& y) {
            std::fill(y.begin(), y.end(), 0.0);
            for (const auto& kv : H) {
                int i = kv.first.first, j = kv.first.second;
                const double* m = kv.second.a;
                for (int r = 0; r < 3; r++)
                    for (int c = 0; c < 3; c++) {
                        y[3 * i + r] += m[r * 3 + c] * x[3 * j + c];
                        if (i != j) y[3 * j + c] += m[r * 3 + c] * x[3 * i + r];
                    }
            }
        };
        auto precond = [&](const std::vector<double>& r, std::vector<double>& z) {
            for (int i = 0; i < n; i++)
                for (int a = 0; a < 3; a++) {
                    double s = 0;
                    for (int c = 0; c < 3; c++) s += Pinv[9 * i + a * 3 + c] * r[3 * i + c];
                    z[3 * i + a] = s;
                }
        };
        // Solve H dx = -b.
        std::vector<double> x(3 * n, 0.0), r(3 * n), z(3 * n), p(3 * n), Ap(3 * n);
        for (int k = 0; k < 3 * n; k++) r[k] = -b[k];
        precond(r, z);
        p = z;
        double rz = 0, r0 = 0;
        for (int k = 0; k < 3 * n; k++) { rz += r[k] * z[k]; r0 += r[k] * r[k]; }
        if (r0 < 1e-18) break;
        for (int cg = 0; cg < 3 * n + 50 && cg < 600; cg++) {
            matvec(p, Ap);
            double pAp = 0;
            for (int k = 0; k < 3 * n; k++) pAp += p[k] * Ap[k];
            if (std::fabs(pAp) < 1e-30) break;
            double alpha = rz / pAp, rr = 0;
            for (int k = 0; k < 3 * n; k++) { x[k] += alpha * p[k]; r[k] -= alpha * Ap[k]; rr += r[k] * r[k]; }
            if (rr < 1e-14 * r0) break;
            precond(r, z);
            double rz2 = 0;
            for (int k = 0; k < 3 * n; k++) rz2 += r[k] * z[k];
            double beta = rz2 / rz;
            rz = rz2;
            for (int k = 0; k < 3 * n; k++) p[k] = z[k] + beta * p[k];
        }
        double step = 0;
        for (int i = 1; i < n; i++) {
            nodes[i].x += x[3 * i];
            nodes[i].y += x[3 * i + 1];
            nodes[i].theta = wrap_angle(nodes[i].theta + x[3 * i + 2]);
            step += std::fabs(x[3 * i]) + std::fabs(x[3 * i + 1]) + std::fabs(x[3 * i + 2]);
        }
        if (step < 1e-6 * n) break;
    }
    return chi2();
}

}  // namespace px
