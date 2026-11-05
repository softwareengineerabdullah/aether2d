#pragma once

#include "aether/math/Matrix2x2.hpp"
#include "aether/math/Vector2D.hpp"

namespace aether {

// Konum + yönelim. Döndürme matrisi yerine açı saklanır; matris ihtiyaç anında
// üretilir, böylece matrisin ortogonallikten sapması engellenir.
class Transform {
public:
    Vector2D position;
    float angle{0.0f};                                 // radyan

    constexpr Transform() = default;
    constexpr Transform(const Vector2D& position, float angle) : position(position), angle(angle) {}

    Matrix2x2 rotation() const { return Matrix2x2::rotation(angle); }
    Vector2D toWorld(const Vector2D& local) const;     // R·p + t
    Vector2D toLocal(const Vector2D& world) const;     // Rᵀ·(p − t)
    Vector2D rotate(const Vector2D& v) const;          // yalnızca döndürme (yön vektörleri için)
};

} // namespace aether
