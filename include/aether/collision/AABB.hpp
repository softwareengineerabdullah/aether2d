#pragma once

#include "aether/math/Vector2D.hpp"

namespace aether {

// Eksen hizalı sınırlayıcı kutu (Axis-Aligned Bounding Box).
// Geniş fazda (QuadTree, 7. hafta) hızlı ön eleme için kullanılır.
struct AABB {
    Vector2D min;
    Vector2D max;

    constexpr bool overlaps(const AABB& o) const {
        return min.x <= o.max.x && max.x >= o.min.x && min.y <= o.max.y && max.y >= o.min.y;
    }
    constexpr bool contains(const Vector2D& p) const {
        return p.x >= min.x && p.x <= max.x && p.y >= min.y && p.y <= max.y;
    }
    constexpr Vector2D center() const { return (min + max) * 0.5f; }
    constexpr Vector2D size() const { return max - min; }
    constexpr float area() const { return (max.x - min.x) * (max.y - min.y); }
};

} // namespace aether
