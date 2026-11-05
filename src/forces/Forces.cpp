#include <cmath>

#include "aether/core/Exceptions.hpp"
#include "aether/dynamics/RigidBody.hpp"
#include "aether/forces/DragForceGenerator.hpp"
#include "aether/forces/ForceGenerator.hpp"
#include "aether/forces/GravityGenerator.hpp"
#include "aether/forces/SpringForceGenerator.hpp"

namespace aether {

// ---------------------------------------------------------------- ForceGenerator

bool ForceGenerator::affects(const RigidBody& body) const {
    return !body.isStatic();
}

float ForceGenerator::potentialEnergy(const RigidBody&) const {
    return 0.0f;
}

// ---------------------------------------------------------------- Gravity

void GravityGenerator::applyForce(RigidBody& body, float) {
    body.applyForce(gravity_ * body.mass());
}

float GravityGenerator::potentialEnergy(const RigidBody& body) const {
    return body.isStatic() ? 0.0f : -body.mass() * gravity_.dot(body.position());
}

// ---------------------------------------------------------------- Spring

namespace {
void validateSpring(const RigidBody* a, float k, float rest, float damping) {
    if (a == nullptr) throw InvalidPhysicsParameterException("Yay icin a cismi bos olamaz");
    if (!std::isfinite(k) || k < 0.0f) throw InvalidPhysicsParameterException("stiffness", k, "negatif olamaz");
    if (!std::isfinite(rest) || rest < 0.0f) throw InvalidPhysicsParameterException("restLength", rest, "negatif olamaz");
    if (!std::isfinite(damping) || damping < 0.0f) throw InvalidPhysicsParameterException("damping", damping, "negatif olamaz");
}
} // namespace

SpringForceGenerator::SpringForceGenerator(RigidBody* a, RigidBody* b, float stiffness, float restLength,
                                           float damping)
    : a_(a), b_(b), k_(stiffness), restLength_(restLength), damping_(damping) {
    validateSpring(a, stiffness, restLength, damping);
    if (b == nullptr || b == a) throw InvalidPhysicsParameterException("Yay icin iki farkli cisim gerekli");
}

SpringForceGenerator::SpringForceGenerator(RigidBody* a, const Vector2D& anchor, float stiffness, float restLength,
                                           float damping)
    : a_(a), b_(nullptr), anchor_(anchor), k_(stiffness), restLength_(restLength), damping_(damping) {
    validateSpring(a, stiffness, restLength, damping);
}

bool SpringForceGenerator::affects(const RigidBody& body) const {
    return &body == a_ || &body == b_;
}

Vector2D SpringForceGenerator::endB() const {
    return b_ ? b_->position() : anchor_;
}

Vector2D SpringForceGenerator::forceOnA() const {
    const Vector2D d = a_->position() - endB();
    const float len = d.length();
    if (len <= Vector2D::EPSILON) return {};
    const Vector2D dir = d / len;
    const Vector2D relVel = a_->velocity() - (b_ ? b_->velocity() : Vector2D{});
    const float magnitude = -k_ * (len - restLength_) - damping_ * relVel.dot(dir);
    return dir * magnitude;
}

void SpringForceGenerator::applyForce(RigidBody& body, float) {
    const Vector2D f = forceOnA();
    if (&body == a_) {
        body.applyForce(f);
    } else if (&body == b_) {
        body.applyForce(-f);                           // Newton'un 3. yasası
    }
}

float SpringForceGenerator::potentialEnergy(const RigidBody& body) const {
    if (&body != a_) return 0.0f;                      // yay enerjisini bir kez say
    const float x = (a_->position() - endB()).length() - restLength_;
    return 0.5f * k_ * x * x;
}

// ---------------------------------------------------------------- Drag

DragForceGenerator::DragForceGenerator(float k1, float k2) : k1_(k1), k2_(k2) {
    if (!std::isfinite(k1) || k1 < 0.0f) throw InvalidPhysicsParameterException("k1", k1, "negatif olamaz");
    if (!std::isfinite(k2) || k2 < 0.0f) throw InvalidPhysicsParameterException("k2", k2, "negatif olamaz");
}

void DragForceGenerator::applyForce(RigidBody& body, float) {
    const Vector2D v = body.velocity();
    const float speed = v.length();
    if (speed <= Vector2D::EPSILON) return;
    body.applyForce(v / speed * -(k1_ * speed + k2_ * speed * speed));
}

} // namespace aether
