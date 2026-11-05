#include "aether/collision/PolygonCollider.hpp"

#include <algorithm>
#include <cmath>

#include "aether/collision/BoxCollider.hpp"
#include "aether/collision/CircleCollider.hpp"
#include "aether/collision/CollisionAlgorithms.hpp"
#include "aether/core/Exceptions.hpp"

namespace aether {

namespace {

// İşaretli alan (shoelace). CCW için pozitif.
float signedArea(const std::vector<Vector2D>& v) {
    float a = 0.0f;
    for (std::size_t i = 0; i < v.size(); ++i) {
        a += v[i].cross(v[(i + 1) % v.size()]);
    }
    return 0.5f * a;
}

Vector2D areaCentroid(const std::vector<Vector2D>& v, float signedA) {
    Vector2D c;
    for (std::size_t i = 0; i < v.size(); ++i) {
        const Vector2D& p = v[i];
        const Vector2D& q = v[(i + 1) % v.size()];
        c += (p + q) * p.cross(q);
    }
    return c / (6.0f * signedA);
}

} // namespace

PolygonCollider::PolygonCollider(std::vector<Vector2D> vertices) : vertices_(std::move(vertices)) {
    if (vertices_.size() < 3) {
        throw InvalidPhysicsParameterException("vertices", static_cast<float>(vertices_.size()),
                                               "cokgen en az 3 koseli olmali");
    }
    if (vertices_.size() > MAX_POLYGON_VERTICES) {
        throw InvalidPhysicsParameterException("vertices", static_cast<float>(vertices_.size()),
                                               "cokgen en fazla 16 koseli olabilir");
    }

    float a = signedArea(vertices_);
    if (std::fabs(a) <= Vector2D::EPSILON) {
        throw InvalidPhysicsParameterException("area", a, "cokgenin alani sifir olamaz");
    }
    if (a < 0.0f) {                                    // CW verilmişse CCW'ye çevir
        std::reverse(vertices_.begin(), vertices_.end());
        a = -a;
    }

    // Konvekslik: ardışık kenarların çapraz çarpımı hep pozitif olmalı
    const std::size_t n = vertices_.size();
    for (std::size_t i = 0; i < n; ++i) {
        const Vector2D e1 = vertices_[(i + 1) % n] - vertices_[i];
        const Vector2D e2 = vertices_[(i + 2) % n] - vertices_[(i + 1) % n];
        if (e1.cross(e2) <= 0.0f) {
            throw InvalidPhysicsParameterException("vertices", static_cast<float>(i + 1),
                                                   "cokgen konveks degil (bu koseden bozuluyor)");
        }
    }

    // Ağırlık merkezini yerel orijine taşı: dönme bu nokta etrafında olur
    const Vector2D c = areaCentroid(vertices_, a);
    for (Vector2D& v : vertices_) v -= c;
    area_ = a;
}

PolygonCollider PolygonCollider::regular(int sides, float radius) {
    if (sides < 3) {
        throw InvalidPhysicsParameterException("sides", static_cast<float>(sides), "en az 3 olmali");
    }
    if (!(radius > 0.0f)) {
        throw InvalidPhysicsParameterException("radius", radius, "pozitif olmali");
    }
    std::vector<Vector2D> v;
    v.reserve(static_cast<std::size_t>(sides));
    const float step = 2.0f * 3.14159265358979f / static_cast<float>(sides);
    for (int i = 0; i < sides; ++i) {
        const float t = step * static_cast<float>(i);
        v.emplace_back(radius * std::cos(t), radius * std::sin(t));
    }
    return PolygonCollider(std::move(v));
}

std::vector<Vector2D> PolygonCollider::worldVertices() const {
    std::vector<Vector2D> out;
    out.reserve(vertices_.size());
    for (const Vector2D& v : vertices_) out.push_back(transform_.toWorld(v));
    return out;
}

void PolygonCollider::worldVertices(VertexBuffer& out) const {
    out.clear();
    for (const Vector2D& v : vertices_) out.push(transform_.toWorld(v));
}

float PolygonCollider::area() const {
    return area_;
}

float PolygonCollider::inertia(float mass) const {
    // Üçgen yelpazesi ile ağırlık merkezine göre eylemsizlik momenti
    float num = 0.0f;
    float den = 0.0f;
    for (std::size_t i = 0; i < vertices_.size(); ++i) {
        const Vector2D& p = vertices_[i];
        const Vector2D& q = vertices_[(i + 1) % vertices_.size()];
        const float c = std::fabs(p.cross(q));
        num += c * (p.dot(p) + p.dot(q) + q.dot(q));
        den += c;
    }
    return mass * num / (6.0f * den);
}

AABB PolygonCollider::computeAABB(const Transform& t) const {
    Vector2D first = t.toWorld(vertices_.front());
    AABB box{first, first};
    for (const Vector2D& v : vertices_) {
        const Vector2D w = t.toWorld(v);
        box.min.x = std::fmin(box.min.x, w.x);
        box.min.y = std::fmin(box.min.y, w.y);
        box.max.x = std::fmax(box.max.x, w.x);
        box.max.y = std::fmax(box.max.y, w.y);
    }
    return box;
}

void PolygonCollider::worldOutline(std::vector<Vector2D>& out, int) const {
    out.clear();
    for (const Vector2D& v : vertices_) out.push_back(transform_.toWorld(v));
}

bool PolygonCollider::containsPoint(const Vector2D& worldPoint) const {
    return algo::pointInConvexPolygon(vertices_, transform_.toLocal(worldPoint));
}

CollisionManifold PolygonCollider::checkCollision(const Collider& other) const {
    return other.checkCollisionWith(*this);
}

// Köşeler yığındaki VertexBuffer'a yazılır: dar faz heap'e dokunmaz (8. hafta).

CollisionManifold PolygonCollider::checkCollisionWith(const CircleCollider& circle) const {
    VertexBuffer v;
    worldVertices(v);
    return algo::polygonVsCircle(v, circle.center(), circle.radius()).flipped();
}

CollisionManifold PolygonCollider::checkCollisionWith(const BoxCollider& box) const {
    VertexBuffer v;
    worldVertices(v);
    return algo::polygonVsPolygon(box.worldVertices(), v);
}

CollisionManifold PolygonCollider::checkCollisionWith(const PolygonCollider& poly) const {
    VertexBuffer mine, theirs;
    worldVertices(mine);
    poly.worldVertices(theirs);
    return algo::polygonVsPolygon(theirs, mine);
}

std::unique_ptr<Collider> PolygonCollider::clone() const {
    return std::make_unique<PolygonCollider>(*this);
}

} // namespace aether
