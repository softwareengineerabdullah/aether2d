#include "aether/collision/CircleCollider.hpp"

#include <cmath>

#include "aether/collision/BoxCollider.hpp"
#include "aether/collision/CollisionAlgorithms.hpp"
#include "aether/collision/PolygonCollider.hpp"
#include "aether/core/Exceptions.hpp"

namespace aether {

namespace {
constexpr float PI = 3.14159265358979f;
}

CircleCollider::CircleCollider(float radius) : radius_(radius) {
    if (!std::isfinite(radius) || radius <= 0.0f) {
        throw InvalidPhysicsParameterException("radius", radius, "pozitif olmali");
    }
}

float CircleCollider::area() const {
    return PI * radius_ * radius_;
}

float CircleCollider::inertia(float mass) const {
    return 0.5f * mass * radius_ * radius_;            // dolu disk: ½ m r²
}

AABB CircleCollider::computeAABB(const Transform& t) const {
    const Vector2D r{radius_, radius_};
    return {t.position - r, t.position + r};
}

void CircleCollider::worldOutline(std::vector<Vector2D>& out, int segments) const {
    out.clear();
    const float step = 2.0f * PI / static_cast<float>(segments);
    for (int i = 0; i < segments; ++i) {
        const float t = transform_.angle + step * static_cast<float>(i);
        out.push_back(center() + Vector2D{std::cos(t), std::sin(t)} * radius_);
    }
}

bool CircleCollider::containsPoint(const Vector2D& worldPoint) const {
    return (worldPoint - center()).lengthSquared() <= radius_ * radius_;
}

// 1. gönderim: *this'in türü (Circle) burada kesinleşti, karşı tarafa devret.
CollisionManifold CircleCollider::checkCollision(const Collider& other) const {
    return other.checkCollisionWith(*this);
}

// 2. gönderim: "circle ile *this" çarpışması, normal circle'dan *this'e.
CollisionManifold CircleCollider::checkCollisionWith(const CircleCollider& circle) const {
    return algo::circleVsCircle(circle.center(), circle.radius(), center(), radius_);
}

CollisionManifold CircleCollider::checkCollisionWith(const BoxCollider& box) const {
    const auto v = box.worldVertices();
    return algo::polygonVsCircle({v.begin(), v.end()}, center(), radius_);
}

CollisionManifold CircleCollider::checkCollisionWith(const PolygonCollider& poly) const {
    return algo::polygonVsCircle(poly.worldVertices(), center(), radius_);
}

std::unique_ptr<Collider> CircleCollider::clone() const {
    return std::make_unique<CircleCollider>(*this);
}

} // namespace aether
