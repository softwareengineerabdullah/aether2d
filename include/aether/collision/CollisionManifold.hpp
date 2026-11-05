#pragma once

#include <iosfwd>

#include "aether/math/Vector2D.hpp"

namespace aether {

// Dar faz çarpışma sonucu. A.checkCollision(B) için normal daima A'dan B'ye
// doğru birim vektördür; penetration iki şeklin iç içe geçme derinliğidir.
struct CollisionManifold {
    bool colliding{false};
    Vector2D normal;
    float penetration{0.0f};
    Vector2D contact;                                  // yaklaşık temas noktası (dünya koordinatı)

    static CollisionManifold none() { return {}; }

    // B.checkCollision(A) sonucunu A.checkCollision(B) biçimine çevirir.
    CollisionManifold flipped() const {
        CollisionManifold m = *this;
        m.normal = -normal;
        return m;
    }
};

std::ostream& operator<<(std::ostream& os, const CollisionManifold& m);

} // namespace aether
