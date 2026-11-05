#pragma once

#include <iosfwd>

#include "aether/math/Vector2D.hpp"

namespace aether {

// 2x2 matris; düzlemde döndürme için kullanılır.
// | m00 m01 |
// | m10 m11 |
class Matrix2x2 {
public:
    float m00{1.0f}, m01{0.0f};
    float m10{0.0f}, m11{1.0f};                        // varsayılan: birim matris

    constexpr Matrix2x2() = default;
    constexpr Matrix2x2(float a, float b, float c, float d) : m00(a), m01(b), m10(c), m11(d) {}

    static Matrix2x2 rotation(float radians);

    constexpr Matrix2x2 transpose() const { return {m00, m10, m01, m11}; }
    constexpr float determinant() const { return m00 * m11 - m01 * m10; }

    constexpr Vector2D operator*(const Vector2D& v) const {
        return {m00 * v.x + m01 * v.y, m10 * v.x + m11 * v.y};
    }
    constexpr Matrix2x2 operator*(const Matrix2x2& o) const {
        return {m00 * o.m00 + m01 * o.m10, m00 * o.m01 + m01 * o.m11,
                m10 * o.m00 + m11 * o.m10, m10 * o.m01 + m11 * o.m11};
    }

    bool operator==(const Matrix2x2& o) const;
};

std::ostream& operator<<(std::ostream& os, const Matrix2x2& m);

} // namespace aether
