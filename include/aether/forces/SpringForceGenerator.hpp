#pragma once

#include "aether/forces/ForceGenerator.hpp"
#include "aether/math/Vector2D.hpp"

namespace aether {

// Hooke yasası: F = −k·(|d| − L)·d̂ − c·(v_bağıl·d̂)·d̂
// İki cisim arasında ya da bir cisim ile dünyaya sabit bir nokta arasında çalışır.
// Cisimlere sahip olmaz (non-owning); cisimlerin yaşam süresi PhysicsWorld'e aittir.
class SpringForceGenerator final : public ForceGenerator {
public:
    SpringForceGenerator(RigidBody* a, RigidBody* b, float stiffness, float restLength, float damping = 0.0f);
    SpringForceGenerator(RigidBody* a, const Vector2D& anchor, float stiffness, float restLength, float damping = 0.0f);

    bool affects(const RigidBody& body) const override;
    void applyForce(RigidBody& body, float dt) override;
    float potentialEnergy(const RigidBody& body) const override;   // ½·k·x² (yalnızca a için sayılır)
    const char* name() const override { return "Spring"; }

    float stiffness() const noexcept { return k_; }
    float restLength() const noexcept { return restLength_; }
    const RigidBody* bodyA() const noexcept { return a_; }
    const RigidBody* bodyB() const noexcept { return b_; }
    Vector2D endB() const;                             // b'nin konumu ya da sabit nokta

private:
    Vector2D forceOnA() const;

    RigidBody* a_;
    RigidBody* b_;                                     // nullptr ise anchor_ kullanılır
    Vector2D anchor_;
    float k_;
    float restLength_;
    float damping_;
};

} // namespace aether
