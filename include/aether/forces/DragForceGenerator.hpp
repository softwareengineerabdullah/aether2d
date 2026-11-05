#pragma once

#include "aether/forces/ForceGenerator.hpp"

namespace aether {

// Hava/sıvı direnci: F = −v̂·(k1·|v| + k2·|v|²)
// k1 doğrusal (düşük hız, viskoz), k2 karesel (yüksek hız, türbülanslı) terimdir.
class DragForceGenerator final : public ForceGenerator {
public:
    DragForceGenerator(float k1, float k2);

    void applyForce(RigidBody& body, float dt) override;
    const char* name() const override { return "Drag"; }

    float k1() const noexcept { return k1_; }
    float k2() const noexcept { return k2_; }

private:
    float k1_;
    float k2_;
};

} // namespace aether
