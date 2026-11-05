#pragma once

#include <iosfwd>

#include "aether/math/Vector2D.hpp"

namespace aether {

// Dar faz çarpışma sonucu. A.checkCollision(B) için normal daima A'dan B'ye
// doğru birim vektördür; penetration iki şeklin iç içe geçme derinliğidir.
// Kutu/çokgen yüz yüze temasta iki temas noktası üretilir (clipping), böylece
// zemine oturan bir kutu tek köşesi üzerinde sallanmaz.
struct CollisionManifold {
    static constexpr int MAX_CONTACTS = 2;

    bool colliding{false};
    Vector2D normal;
    float penetration{0.0f};
    Vector2D contacts[MAX_CONTACTS];                   // dünya koordinatında temas noktaları
    int contactCount{0};

    static CollisionManifold none() { return {}; }

    void addContact(const Vector2D& p) {
        if (contactCount < MAX_CONTACTS) contacts[contactCount++] = p;
    }

    // B.checkCollision(A) sonucunu A.checkCollision(B) biçimine çevirir.
    CollisionManifold flipped() const {
        CollisionManifold m = *this;
        m.normal = -normal;
        return m;
    }
};

std::ostream& operator<<(std::ostream& os, const CollisionManifold& m);

} // namespace aether
