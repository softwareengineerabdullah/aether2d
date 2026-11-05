#pragma once

#include "aether/forces/ForceGenerator.hpp"
#include "aether/math/Vector2D.hpp"

namespace aether {

// Düzgün kütleçekim alanı: F = m·g
class GravityGenerator final : public ForceGenerator {
public:
    explicit GravityGenerator(const Vector2D& gravity = {0.0f, -9.81f}) : gravity_(gravity) {}

    void applyForce(RigidBody& body, float dt) override;
    float potentialEnergy(const RigidBody& body) const override;   // U = −m·g·p
    const char* name() const override { return "Gravity"; }

    const Vector2D& gravity() const noexcept { return gravity_; }
    void setGravity(const Vector2D& g) noexcept { gravity_ = g; }

private:
    Vector2D gravity_;
};

} // namespace aether
