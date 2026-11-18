// 2D pose graph (keyframe poses on the floor + odometry and loop-closure constraints),
// Gauss-Newton with a block-Jacobi preconditioned conjugate-gradient solve: the system is
// block-sparse (a chain plus a few loop edges), so this scales to thousands of keyframes.
#pragma once
#include <vector>

#include "pxmath.hpp"

namespace px {

struct PoseEdge {
    int i, j;
    SE2 z;              // measured pose of j in i
    double info[3];     // diagonal information (x, y, theta)
    bool loop = false;
};

struct PoseGraph {
    std::vector<SE2> nodes;
    std::vector<PoseEdge> edges;
    // Returns the final chi2. Node 0 is held fixed.
    double optimize(int iterations = 10);
    double chi2() const;
};

}  // namespace px
