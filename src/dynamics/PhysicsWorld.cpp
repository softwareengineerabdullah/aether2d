#include "aether/dynamics/PhysicsWorld.hpp"

#include <algorithm>
#include <functional>

#include "aether/core/Exceptions.hpp"

namespace aether {

PhysicsWorld::PhysicsWorld(const ImpulseSolver::Settings& solverSettings) : solver_(solverSettings) {}

RigidBody* PhysicsWorld::createBody(BodyDef def) {
    if (!def.collider) throw InvalidPhysicsParameterException("BodyDef.collider bos olamaz");
    auto body = std::make_unique<RigidBody>(std::move(def.collider), def.mass, def.material);
    body->setPosition(def.position);
    body->setAngle(def.angle);
    body->setVelocity(def.velocity);
    body->setAngularVelocity(def.angularVelocity);
    bodies_.push_back(std::move(body));
    return bodies_.back().get();
}

void PhysicsWorld::destroyBody(RigidBody* body) {
    auto it = std::find_if(bodies_.begin(), bodies_.end(), [body](const auto& p) { return p.get() == body; });
    if (it != bodies_.end()) bodies_.erase(it);
}

void PhysicsWorld::removeForce(const ForceGenerator* f) {
    auto it = std::find_if(forces_.begin(), forces_.end(), [f](const auto& p) { return p.get() == f; });
    if (it != forces_.end()) forces_.erase(it);
}

void PhysicsWorld::step(float dt) {
    stats_ = {};
    stats_.bodies = static_cast<int>(bodies_.size());

    applyForces(dt);                                   // 1) dış kuvvetler (polimorfik)
    for (auto& b : bodies_) b->integrateForces(dt);    // 2) v += a·dt
    broadPhase();                                      // 3) aday çiftler (AABB)
    narrowPhase();                                     // 4) Double Dispatch ile temaslar
    warmStart();                                       //    geçen adımın itmelerini eşleştir

    for (Contact& c : contacts_) solver_.prepare(c);   // 5) sekme hedefleri
    for (int it = 0; it < solver_.settings().iterations; ++it) {
        for (Contact& c : contacts_) solver_.resolve(c);   // 6) itme ile hız düzeltmesi
    }
    for (auto& b : bodies_) b->integrateVelocity(dt);  // 7) x += v·dt
    for (Contact& c : contacts_) solver_.positionalCorrection(c);   // 8) iç içe geçmeyi gider

    computeEnergy();
}

void PhysicsWorld::applyForces(float dt) {
    for (auto& f : forces_) {
        for (auto& b : bodies_) {
            if (f->affects(*b)) f->applyForce(*b, dt);
        }
    }
}

void PhysicsWorld::broadPhase() {
    // Kaba kuvvet (brute-force): her çift için AABB testi, O(N²)
    pairs_.clear();
    for (std::size_t i = 0; i < bodies_.size(); ++i) {
        const AABB a = bodies_[i]->collider()->computeAABB();
        for (std::size_t j = i + 1; j < bodies_.size(); ++j) {
            ++stats_.broadPhaseTests;
            if (bodies_[i]->isStatic() && bodies_[j]->isStatic()) continue;
            if (a.overlaps(bodies_[j]->collider()->computeAABB())) {
                pairs_.emplace_back(bodies_[i].get(), bodies_[j].get());
            }
        }
    }
    stats_.candidatePairs = static_cast<int>(pairs_.size());
}

namespace {
bool contactLess(const Contact& x, const Contact& y) {
    return x.a != y.a ? std::less<const RigidBody*>()(x.a, y.a) : std::less<const RigidBody*>()(x.b, y.b);
}
} // namespace

void PhysicsWorld::narrowPhase() {
    std::swap(contacts_, previousContacts_);           // bellek yeniden kullanılır
    contacts_.clear();
    for (auto [a, b] : pairs_) {
        // Çiftin sırası adımdan adıma sabit olsun (warm starting eşleşmesi için)
        if (std::less<const RigidBody*>()(b, a)) std::swap(a, b);
        CollisionManifold m = a->collider()->checkCollision(*b->collider());
        if (!m.colliding) continue;
        Contact c;
        c.a = a;
        c.b = b;
        c.manifold = m;
        contacts_.push_back(c);
    }
    std::sort(contacts_.begin(), contacts_.end(), contactLess);
    stats_.contacts = static_cast<int>(contacts_.size());
}

void PhysicsWorld::warmStart() {
    // İki sıralı liste birleştirme (merge) ile eşleştirilir: O(n), ek bellek yok.
    auto prev = previousContacts_.begin();
    for (Contact& c : contacts_) {
        while (prev != previousContacts_.end() && contactLess(*prev, c)) ++prev;
        if (prev == previousContacts_.end() || prev->a != c.a || prev->b != c.b) continue;
        // Temas noktalarını yakınlığa göre eşle; uzaklaşmış nokta sıfırdan başlar.
        for (int i = 0; i < c.manifold.contactCount; ++i) {
            for (int j = 0; j < prev->manifold.contactCount; ++j) {
                if ((c.manifold.contacts[i] - prev->manifold.contacts[j]).lengthSquared() < 0.01f) {
                    c.normalImpulse[i] = prev->normalImpulse[j];
                    c.tangentImpulse[i] = prev->tangentImpulse[j];
                    break;
                }
            }
        }
    }
}

void PhysicsWorld::computeEnergy() {
    for (auto& b : bodies_) {
        stats_.kineticEnergy += b->kineticEnergy();
        for (auto& f : forces_) stats_.potentialEnergy += f->potentialEnergy(*b);
    }
}

float PhysicsWorld::totalEnergy() const {
    return stats_.kineticEnergy + stats_.potentialEnergy;
}

} // namespace aether
