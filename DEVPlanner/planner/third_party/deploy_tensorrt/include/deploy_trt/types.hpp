#pragma once

#include <array>
#include <vector>

namespace devdiffusion::trt {

using Vec3 = std::array<float, 3>;
using Vec3Sequence = std::vector<Vec3>;

inline Vec3 Vec3Sub(const Vec3& a, const Vec3& b) {
    return Vec3{a[0] - b[0], a[1] - b[1], a[2] - b[2]};
}

inline Vec3 Vec3Mul(const Vec3& a, const Vec3& b) {
    return Vec3{a[0] * b[0], a[1] * b[1], a[2] * b[2]};
}

inline Vec3 Vec3Div(const Vec3& a, const Vec3& b) {
    return Vec3{a[0] / b[0], a[1] / b[1], a[2] / b[2]};
}

inline Vec3 Vec3Add(const Vec3& a, const Vec3& b) {
    return Vec3{a[0] + b[0], a[1] + b[1], a[2] + b[2]};
}

}  // namespace devdiffusion::trt
