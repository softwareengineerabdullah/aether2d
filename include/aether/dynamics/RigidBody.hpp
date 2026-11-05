#pragma once

#include <memory>

#include "aether/dynamics/Material.hpp"
#include "aether/math/Transform.hpp"
#include "aether/math/Vector2D.hpp"

namespace aether {

class Collider;

// Katı cisim. Tüm durum private tutulur; kütle ve malzeme yalnızca doğrulama
// yapan setter'lar üzerinden değiştirilebilir. mass == 0 statik (sonsuz kütleli)
// cisim demektir ve invMass = 0 olarak saklanır.
class RigidBody {
public:
    RigidBody(std::unique_ptr<Collider> collider, float mass, const Material& material = Material{});
    ~RigidBody();

    // Cisim tek bir çarpışma şekline sahiptir; kopyalanamaz, taşınabilir.
    RigidBody(const RigidBody&) = delete;
    RigidBody& operator=(const RigidBody&) = delete;
    RigidBody(RigidBody&&) noexcept;
    RigidBody& operator=(RigidBody&&) noexcept;

    // Kuvvet ve tork biriktirme (bir sonraki integrate çağrısında tüketilir)
    void applyForce(const Vector2D& force);
    void applyForceAtPoint(const Vector2D& force, const Vector2D& worldPoint);
    void applyTorque(float torque);
    void applyImpulse(const Vector2D& impulse, const Vector2D& contactArm);

    // Semi-Implicit Euler: önce hız, sonra yeni hızla konum güncellenir.
    // PhysicsWorld iki yarıyı ayrı çağırır; çarpışma çözücü arada hızları düzeltir.
    void integrate(float dt);                          // = integrateForces + integrateVelocity
    void integrateForces(float dt);                    // v += a·dt, ω += α·dt; biriken kuvvetler sıfırlanır
    void integrateVelocity(float dt);                  // x += v·dt, θ += ω·dt
    void translate(const Vector2D& delta);             // konumsal düzeltme için

    // Kütle
    void setMass(float mass);
    float mass() const noexcept { return mass_; }
    float invMass() const noexcept { return invMass_; }
    float inertia() const noexcept { return inertia_; }
    float invInertia() const noexcept { return invInertia_; }
    bool isStatic() const noexcept { return invMass_ == 0.0f; }

    // Durum
    const Transform& transform() const noexcept { return transform_; }
    const Vector2D& position() const noexcept { return transform_.position; }
    float angle() const noexcept { return transform_.angle; }
    const Vector2D& velocity() const noexcept { return velocity_; }
    const Vector2D& acceleration() const noexcept { return acceleration_; }
    float angularVelocity() const noexcept { return angularVelocity_; }

    void setPosition(const Vector2D& p);
    void setAngle(float radians);
    void setVelocity(const Vector2D& v);
    void setAngularVelocity(float w);

    const Material& material() const noexcept { return material_; }
    void setMaterial(const Material& m) { material_ = m; }

    const Collider* collider() const noexcept { return collider_.get(); }

    // Dünya içindeki kalıcı kimlik (oluşturulma sırası). Temasların sıralanması
    // bellek adresine değil buna dayanır; böylece simülasyon her çalıştırmada
    // birebir aynı sonucu verir (belirlenimcilik).
    unsigned id() const noexcept { return id_; }

    float kineticEnergy() const;

private:
    friend class PhysicsWorld;                         // id'yi yalnızca dünya atar

    void recomputeInertia();
    void syncCollider();

    Transform transform_;
    Vector2D velocity_;
    Vector2D acceleration_;                            // son adımda uygulanan ivme
    Vector2D forceAccum_;
    float angularVelocity_{0.0f};
    float torqueAccum_{0.0f};

    float mass_{0.0f};
    float invMass_{0.0f};
    float inertia_{0.0f};
    float invInertia_{0.0f};

    Material material_;
    std::unique_ptr<Collider> collider_;
    unsigned id_{0};
};

} // namespace aether
