#include "aether/dynamics/PhysicsWorld.hpp"

#include <algorithm>

#include "aether/core/Exceptions.hpp"

namespace aether {

PhysicsWorld::PhysicsWorld(const ImpulseSolver::Settings& solverSettings) : solver_(solverSettings) {}

RigidBody* PhysicsWorld::createBody(BodyDef def) {
    if (!def.collider) throw InvalidPhysicsParameterException("BodyDef.collider bos olamaz");
    RigidBody* body = pool_.acquire(std::move(def.collider), def.mass, def.material);
    body->setPosition(def.position);
    body->setAngle(def.angle);
    body->setVelocity(def.velocity);
    body->setAngularVelocity(def.angularVelocity);
    body->id_ = nextId_++;
    bodies_.push_back(body);
    return body;
}

void PhysicsWorld::destroyBody(RigidBody* body) {
    auto it = std::find(bodies_.begin(), bodies_.end(), body);
    if (it == bodies_.end()) return;
    bodies_.erase(it);
    // Silinen cismi gösteren temaslar warm starting'de kullanılmasın
    previousContacts_.clear();
    contacts_.clear();
    pool_.release(body);                               // yuva serbest listeye döner
}

void PhysicsWorld::reserveBodies(std::size_t n) {
    pool_.reserve(n);
    bodies_.reserve(n);
}

void PhysicsWorld::setBroadPhase(std::unique_ptr<BroadPhase> bp) {
    if (!bp) throw InvalidPhysicsParameterException("BroadPhase bos olamaz");
    broadPhase_ = std::move(bp);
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
    findCandidatePairs();                              // 3) geniş faz: aday çiftler (AABB)
    narrowPhase();                                     // 4) Double Dispatch ile temaslar
    matchPreviousContacts();                           //    geçen adımın itmelerini eşleştir

    for (Contact& c : contacts_) solver_.prepare(c);   // 5) sekme hedefleri (önce HEPSİ)
    for (Contact& c : contacts_) solver_.warmStart(c); //    sonra warm starting itmeleri
    for (int it = 0; it < solver_.settings().iterations; ++it) {
        for (Contact& c : contacts_) solver_.resolve(c);   // 6) itme ile hız düzeltmesi
    }
    for (auto& b : bodies_) b->integrateVelocity(dt);  // 7) x += v·dt
    for (Contact& c : contacts_) solver_.positionalCorrection(c);   // 8) iç içe geçmeyi gider

    computeEnergy();
}

void PhysicsWorld::applyForces(float dt) {
    for (auto& f : forces_) {
        for (RigidBody* b : bodies_) {
            if (f->affects(*b)) f->applyForce(*b, dt);
        }
    }
}

void PhysicsWorld::findCandidatePairs() {
    broadPhase_->computePairs(bodies_, pairs_);        // polimorfik: BruteForce ya da QuadTree
    stats_.broadPhaseTests = broadPhase_->lastTests();
    stats_.treeDepth = broadPhase_->structureDepth();
    stats_.treeNodes = broadPhase_->structureNodes();
    stats_.candidatePairs = static_cast<int>(pairs_.size());
}

namespace {
bool contactLess(const Contact& x, const Contact& y) {
    return x.a->id() != y.a->id() ? x.a->id() < y.a->id() : x.b->id() < y.b->id();
}
} // namespace

void PhysicsWorld::narrowPhase() {
    std::swap(contacts_, previousContacts_);           // bellek yeniden kullanılır
    contacts_.clear();
    for (auto [a, b] : pairs_) {
        // Çiftin sırası adımdan adıma sabit olsun (warm starting eşleşmesi için)
        if (b->id() < a->id()) std::swap(a, b);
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

void PhysicsWorld::matchPreviousContacts() {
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
    for (RigidBody* b : bodies_) {
        stats_.kineticEnergy += b->kineticEnergy();
        for (auto& f : forces_) stats_.potentialEnergy += f->potentialEnergy(*b);
    }
}

float PhysicsWorld::totalEnergy() const {
    return stats_.kineticEnergy + stats_.potentialEnergy;
}

} // namespace aether
