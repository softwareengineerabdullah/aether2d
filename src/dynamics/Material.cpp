#include "aether/dynamics/Material.hpp"

#include <cmath>

#include "aether/core/Exceptions.hpp"

namespace aether {

Material::Material(float restitution, float friction) {
    setRestitution(restitution);
    setFriction(friction);
}

void Material::setRestitution(float e) {
    if (!std::isfinite(e) || e < 0.0f || e > 1.0f) {
        throw InvalidPhysicsParameterException("restitution", e, "[0, 1] araliginda olmali");
    }
    restitution_ = e;
}

void Material::setFriction(float mu) {
    if (!std::isfinite(mu) || mu < 0.0f) {
        throw InvalidPhysicsParameterException("friction", mu, "negatif olamaz");
    }
    friction_ = mu;
}

} // namespace aether
