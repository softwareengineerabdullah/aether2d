#pragma once

#include <vector>

#include "aether/collision/Collider.hpp"
#include "aether/collision/VertexBuffer.hpp"

namespace aether {

// Konveks çokgen. Yapıcı, köşeleri doğrular (3..MAX_POLYGON_VERTICES köşe,
// konveks, sıfır olmayan alan), saat yönünün tersine (CCW) sıralar ve ağırlık merkezini
// yerel orijine taşır.
class PolygonCollider final : public Collider {
public:
    explicit PolygonCollider(std::vector<Vector2D> vertices);

    static PolygonCollider regular(int sides, float radius);

    const std::vector<Vector2D>& localVertices() const noexcept { return vertices_; }
    std::vector<Vector2D> worldVertices() const;       // kolaylık sürümü (heap ayırır)
    void worldVertices(VertexBuffer& out) const;       // çarpışma yolunda kullanılan sürüm

    ShapeType type() const override { return ShapeType::Polygon; }
    const char* name() const override { return "Polygon"; }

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
    std::vector<Vector2D> vertices_;
    float area_{0.0f};
};

} // namespace aether
