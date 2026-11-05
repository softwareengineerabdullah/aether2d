#include "aether/math/Vector2D.hpp"

#include <cmath>
#include <ostream>

namespace aether {

bool Vector2D::operator==(const Vector2D& o) const {
    return std::fabs(x - o.x) <= EPSILON && std::fabs(y - o.y) <= EPSILON;
}

float Vector2D::length() const {
    return std::sqrt(lengthSquared());
}

Vector2D Vector2D::normalized() const {
    const float len = length();
    if (len <= EPSILON) {
        return {};
    }
    return *this / len;
}

float printable(float v) {
    return std::fabs(v) < Vector2D::EPSILON ? 0.0f : v;   // -4.37e-08 yerine 0 yazdır
}

std::ostream& operator<<(std::ostream& os, const Vector2D& v) {
    return os << '(' << printable(v.x) << ", " << printable(v.y) << ')';
}

} // namespace aether
