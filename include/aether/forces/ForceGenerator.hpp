#pragma once

namespace aether {

class RigidBody;

// Cisimlere etki eden dış kuvvetlerin soyut arayüzü. PhysicsWorld her adımda
// kayıtlı tüm üreticileri polimorfik olarak çağırır; yeni bir kuvvet türü
// eklemek mevcut kodu değiştirmeyi gerektirmez (Açık/Kapalı Prensibi).
class ForceGenerator {
public:
    virtual ~ForceGenerator() = default;

    // Bu üretici verilen cisme kuvvet uygular mı? (Yay yalnızca iki cismine uygular.)
    virtual bool affects(const RigidBody& body) const;

    virtual void applyForce(RigidBody& body, float dt) = 0;

    // Enerji korunumu telemetrisi için cismin bu kuvvet alanındaki potansiyel enerjisi.
    // Korunumlu olmayan kuvvetler (sürtünme) 0 döndürür.
    virtual float potentialEnergy(const RigidBody& body) const;

    virtual const char* name() const = 0;

protected:
    ForceGenerator() = default;
    ForceGenerator(const ForceGenerator&) = default;
    ForceGenerator& operator=(const ForceGenerator&) = default;
};

} // namespace aether
