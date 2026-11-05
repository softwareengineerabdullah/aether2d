#include "aether/math/Matrix2x2.hpp"

#include <cmath>
#include <ostream>

namespace aether {

Matrix2x2 Matrix2x2::rotation(float radians) {
    const float c = std::cos(radians);
    const float s = std::sin(radians);
    return {c, -s, s, c};
}

bool Matrix2x2::operator==(const Matrix2x2& o) const {
    constexpr float eps = Vector2D::EPSILON;
    return std::fabs(m00 - o.m00) <= eps && std::fabs(m01 - o.m01) <= eps &&
           std::fabs(m10 - o.m10) <= eps && std::fabs(m11 - o.m11) <= eps;
}

std::ostream& operator<<(std::ostream& os, const Matrix2x2& m) {
    return os << "[[" << printable(m.m00) << ", " << printable(m.m01) << "], [" << printable(m.m10) << ", "
              << printable(m.m11) << "]]";
}

} // namespace aether
