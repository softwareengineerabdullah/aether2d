#pragma once

#include <memory>
#include <vector>

#include "aether/collision/AABB.hpp"
#include "aether/collision/CollisionManifold.hpp"
#include "aether/math/Transform.hpp"

namespace aether {

class CircleCollider;
class BoxCollider;
class PolygonCollider;

enum class ShapeType { Circle, Box, Polygon };

// Tüm çarpışma geometrilerinin soyut ana sınıfı.
//
// Double Dispatch: a.checkCollision(b) çağrısı a'nın gerçek türünü sanal
// fonksiyonla çözer; a kendi gövdesinde b.checkCollisionWith(*this) çağırarak
// ikinci gönderimi yapar ve bu kez b'nin gerçek türü çözülür. Böylece şekil
// çifti hiçbir dynamic_cast ya da if-else zinciri olmadan belirlenir.
//
// Sözleşme: checkCollisionWith(x) "x'in *this ile çarpışması"nı hesaplar;
// yani dönen normal x'ten *this'e doğrudur.
class Collider {
public:
    virtual ~Collider() = default;

    virtual ShapeType type() const = 0;
    virtual const char* name() const = 0;

    virtual float area() const = 0;
    virtual float inertia(float mass) const = 0;      // kütle merkezine göre eylemsizlik momenti
    virtual AABB computeAABB(const Transform& t) const = 0;
    AABB computeAABB() const { return computeAABB(transform_); }
    virtual bool containsPoint(const Vector2D& worldPoint) const = 0;
    // Çizim için dünya koordinatında dış hat (daire, segments kenarlı çokgenle yaklaşıklanır)
    virtual void worldOutline(std::vector<Vector2D>& out, int segments = 24) const = 0;

    // 1. gönderim
    virtual CollisionManifold checkCollision(const Collider& other) const = 0;
    // 2. gönderim
    virtual CollisionManifold checkCollisionWith(const CircleCollider& circle) const = 0;
    virtual CollisionManifold checkCollisionWith(const BoxCollider& box) const = 0;
    virtual CollisionManifold checkCollisionWith(const PolygonCollider& poly) const = 0;

    virtual std::unique_ptr<Collider> clone() const = 0;

    // Şeklin dünyadaki yerleşimi; sahibi olan RigidBody tarafından güncellenir.
    const Transform& transform() const noexcept { return transform_; }
    void setTransform(const Transform& t) noexcept { transform_ = t; }

protected:
    Collider() = default;
    Collider(const Collider&) = default;
    Collider& operator=(const Collider&) = default;

    Transform transform_;
};

} // namespace aether
