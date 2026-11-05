#include "aether/collision/BoxCollider.hpp"

#include <cmath>
#include <vector>

#include "aether/collision/CircleCollider.hpp"
#include "aether/collision/CollisionAlgorithms.hpp"
#include "aether/collision/PolygonCollider.hpp"
#include "aether/core/Exceptions.hpp"

namespace aether {

namespace {
std::vector<Vector2D> toVector(const std::array<Vector2D, 4>& a) {
    return {a.begin(), a.end()};
}
} // namespace

BoxCollider::BoxCollider(float width, float height) : width_(width), height_(height) {
    if (!std::isfinite(width) || width <= 0.0f) {
        throw InvalidPhysicsParameterException("width", width, "pozitif olmali");
    }
    if (!std::isfinite(height) || height <= 0.0f) {
        throw InvalidPhysicsParameterException("height", height, "pozitif olmali");
    }
}

std::array<Vector2D, 4> BoxCollider::localVertices() const {
    const float hw = width_ * 0.5f;
    const float hh = height_ * 0.5f;
    return {Vector2D{-hw, -hh}, Vector2D{hw, -hh}, Vector2D{hw, hh}, Vector2D{-hw, hh}};
}

std::array<Vector2D, 4> BoxCollider::worldVertices() const {
    auto v = localVertices();
    for (Vector2D& p : v) p = transform_.toWorld(p);
    return v;
}

float BoxCollider::area() const {
    return width_ * height_;
}

float BoxCollider::inertia(float mass) const {
    return mass * (width_ * width_ + height_ * height_) / 12.0f;
}

AABB BoxCollider::computeAABB(const Transform& t) const {
    // Döndürülmüş kutunun yarı genişlikleri: |R|·(hw, hh)
    const Matrix2x2 r = t.rotation();
    const float hw = width_ * 0.5f;
    const float hh = height_ * 0.5f;
    const Vector2D ext{std::fabs(r.m00) * hw + std::fabs(r.m01) * hh, std::fabs(r.m10) * hw + std::fabs(r.m11) * hh};
    return {t.position - ext, t.position + ext};
}

void BoxCollider::worldOutline(std::vector<Vector2D>& out, int) const {
    const auto v = worldVertices();
    out.assign(v.begin(), v.end());
}

bool BoxCollider::containsPoint(const Vector2D& worldPoint) const {
    const Vector2D local = transform_.toLocal(worldPoint);
    return std::fabs(local.x) <= width_ * 0.5f && std::fabs(local.y) <= height_ * 0.5f;
}

CollisionManifold BoxCollider::checkCollision(const Collider& other) const {
    return other.checkCollisionWith(*this);
}

CollisionManifold BoxCollider::checkCollisionWith(const CircleCollider& circle) const {
    // algoritma normali kutudan daireye verir; sözleşme daireden kutuya ister
    return algo::polygonVsCircle(toVector(worldVertices()), circle.center(), circle.radius()).flipped();
}

CollisionManifold BoxCollider::checkCollisionWith(const BoxCollider& box) const {
    return algo::polygonVsPolygon(toVector(box.worldVertices()), toVector(worldVertices()));
}

CollisionManifold BoxCollider::checkCollisionWith(const PolygonCollider& poly) const {
    return algo::polygonVsPolygon(poly.worldVertices(), toVector(worldVertices()));
}

std::unique_ptr<Collider> BoxCollider::clone() const {
    return std::make_unique<BoxCollider>(*this);
}

} // namespace aether
