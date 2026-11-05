#pragma once

#include "aether/collision/Collider.hpp"

namespace aether {

class CircleCollider final : public Collider {
public:
    explicit CircleCollider(float radius);

    float radius() const noexcept { return radius_; }
    Vector2D center() const noexcept { return transform_.position; }

    ShapeType type() const override { return ShapeType::Circle; }
    const char* name() const override { return "Circle"; }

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
    float radius_;
};

} // namespace aether
