#include "aether/math/Transform.hpp"

namespace aether {

Vector2D Transform::toWorld(const Vector2D& local) const {
    return rotation() * local + position;
}

Vector2D Transform::toLocal(const Vector2D& world) const {
    return rotation().transpose() * (world - position);
}

Vector2D Transform::rotate(const Vector2D& v) const {
    return rotation() * v;
}

} // namespace aether
