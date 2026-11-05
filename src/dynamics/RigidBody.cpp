#include "aether/dynamics/RigidBody.hpp"

#include <cmath>

#include "aether/collision/Collider.hpp"
#include "aether/core/Exceptions.hpp"

namespace aether {

RigidBody::RigidBody(std::unique_ptr<Collider> collider, float mass, const Material& material)
    : material_(material), collider_(std::move(collider)) {
    setMass(mass);
    syncCollider();
}

RigidBody::~RigidBody() = default;
RigidBody::RigidBody(RigidBody&&) noexcept = default;
RigidBody& RigidBody::operator=(RigidBody&&) noexcept = default;

void RigidBody::setMass(float mass) {
    if (!std::isfinite(mass) || mass < 0.0f) {
        throw InvalidPhysicsParameterException("mass", mass, "negatif ya da sonsuz olamaz; statik cisim icin 0");
    }
    mass_ = mass;
    invMass_ = mass > 0.0f ? 1.0f / mass : 0.0f;
    recomputeInertia();
}

void RigidBody::recomputeInertia() {
    // Şekli olmayan cisim noktasal kütle kabul edilir: dönmez.
    inertia_ = (collider_ && mass_ > 0.0f) ? collider_->inertia(mass_) : 0.0f;
    invInertia_ = inertia_ > 0.0f ? 1.0f / inertia_ : 0.0f;
}

void RigidBody::syncCollider() {
    if (collider_) {
        collider_->setTransform(transform_);
    }
}

void RigidBody::applyForce(const Vector2D& force) {
    forceAccum_ += force;
}

void RigidBody::applyForceAtPoint(const Vector2D& force, const Vector2D& worldPoint) {
    forceAccum_ += force;
    torqueAccum_ += (worldPoint - transform_.position).cross(force);
}

void RigidBody::applyTorque(float torque) {
    torqueAccum_ += torque;
}

void RigidBody::applyImpulse(const Vector2D& impulse, const Vector2D& contactArm) {
    velocity_ += impulse * invMass_;
    angularVelocity_ += contactArm.cross(impulse) * invInertia_;
}

namespace {
void checkTimeStep(float dt) {
    if (!(dt > 0.0f)) {
        throw InvalidPhysicsParameterException("dt", dt, "zaman adimi pozitif olmali");
    }
}
} // namespace

void RigidBody::integrate(float dt) {
    integrateForces(dt);
    integrateVelocity(dt);
}

void RigidBody::integrateForces(float dt) {
    checkTimeStep(dt);
    if (isStatic()) {
        forceAccum_ = {};
        torqueAccum_ = 0.0f;
        return;
    }

    // Semi-Implicit (Symplectic) Euler, 1. yarı: hız
    acceleration_ = forceAccum_ * invMass_;
    velocity_ += acceleration_ * dt;                   // v(t+dt) = v(t) + a·dt
    angularVelocity_ += torqueAccum_ * invInertia_ * dt;

    forceAccum_ = {};
    torqueAccum_ = 0.0f;
}

void RigidBody::integrateVelocity(float dt) {
    checkTimeStep(dt);
    if (isStatic()) return;

    // 2. yarı: konum yeni hızla güncellenir
    transform_.position += velocity_ * dt;             // x(t+dt) = x(t) + v(t+dt)·dt
    transform_.angle += angularVelocity_ * dt;
    syncCollider();
}

void RigidBody::translate(const Vector2D& delta) {
    transform_.position += delta;
    syncCollider();
}

void RigidBody::setPosition(const Vector2D& p) {
    transform_.position = p;
    syncCollider();
}

void RigidBody::setAngle(float radians) {
    transform_.angle = radians;
    syncCollider();
}

void RigidBody::setVelocity(const Vector2D& v) {
    velocity_ = v;
}

void RigidBody::setAngularVelocity(float w) {
    angularVelocity_ = w;
}

float RigidBody::kineticEnergy() const {
    return 0.5f * mass_ * velocity_.lengthSquared() + 0.5f * inertia_ * angularVelocity_ * angularVelocity_;
}

} // namespace aether
