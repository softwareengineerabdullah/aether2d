#pragma once

#include <array>

#include "aether/collision/Collider.hpp"

namespace aether {

// Dikdörtgen. Açısı 0 iken AABB, döndürülmüşken OBB gibi davranır.
class BoxCollider final : public Collider {
public:
    BoxCollider(float width, float height);

    float width() const noexcept { return width_; }
    float height() const noexcept { return height_; }

    // Köşeler saat yönünün tersine (CCW) sıralıdır.
    std::array<Vector2D, 4> localVertices() const;
    std::array<Vector2D, 4> worldVertices() const;

    ShapeType type() const override { return ShapeType::Box; }
    const char* name() const override { return "Box"; }

    float area() const override;
    float inertia(float mass) const override;
    AABB computeAABB(const Transform& t) const override;
    using Collider::computeAABB;                       // parametresiz sürümü gizlenmesin
    bool containsPoint(const Vector2D& worldPoint) const override;
    void worldOutline(std::vector<Vector2D>& out, int segments = 24) const override;

    CollisionManifold checkCollision(const Collider& other) const override;
    CollisionManifold checkCollisionWith(const CircleCollider& circle) const override;
    CollisionManifold checkCollisionWith(const BoxCollider& box) const override;
    CollisionManifold checkCollisionWith(const PolygonCollider& poly) const override;

    std::unique_ptr<Collider> clone() const override;

private:
    float width_;
    float height_;
};

} // namespace aether
