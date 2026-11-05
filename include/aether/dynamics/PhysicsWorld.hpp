#pragma once

#include <memory>
#include <vector>

#include "aether/collision/BroadPhase.hpp"
#include "aether/collision/Collider.hpp"
#include "aether/core/ObjectPool.hpp"
#include "aether/dynamics/ImpulseSolver.hpp"
#include "aether/dynamics/Material.hpp"
#include "aether/dynamics/RigidBody.hpp"
#include "aether/forces/ForceGenerator.hpp"

namespace aether {

// Bir cismi oluşturmak için gereken her şey.
struct BodyDef {
    std::unique_ptr<Collider> collider;
    float mass{1.0f};                                  // 0 = statik
    Material material;
    Vector2D position;
    float angle{0.0f};
    Vector2D velocity;
    float angularVelocity{0.0f};
};

// Bir simülasyon adımının ölçümleri (telemetri).
struct StepStats {
    int bodies{0};
    long broadPhaseTests{0};                           // AABB karşılaştırma sayısı
    int treeDepth{0};                                  // QuadTree derinliği (düz taramada 0)
    int treeNodes{0};
    int candidatePairs{0};                             // AABB'si örtüşen çift
    int contacts{0};                                   // dar fazda doğrulanan temas
    float kineticEnergy{0.0f};
    float potentialEnergy{0.0f};
};

// Simülasyon dünyası. Cisimlere, kuvvet üreticilerine ve çözücüye sahiptir
// (bileşim); step(dt) hepsini sırayla işler.
class PhysicsWorld {
public:
    PhysicsWorld() = default;
    explicit PhysicsWorld(const ImpulseSolver::Settings& solverSettings);

    PhysicsWorld(const PhysicsWorld&) = delete;
    PhysicsWorld& operator=(const PhysicsWorld&) = delete;

    RigidBody* createBody(BodyDef def);
    void destroyBody(RigidBody* body);

    template <typename T, typename... Args>
    T* addForce(Args&&... args) {
        auto f = std::make_unique<T>(std::forward<Args>(args)...);
        T* raw = f.get();
        forces_.push_back(std::move(f));
        return raw;
    }
    void removeForce(const ForceGenerator* f);

    void step(float dt);

    // Geniş faz stratejisi (varsayılan: QuadTree)
    void setBroadPhase(std::unique_ptr<BroadPhase> bp);
    const BroadPhase& broadPhase() const noexcept { return *broadPhase_; }

    const std::vector<RigidBody*>& bodies() const noexcept { return bodies_; }
    std::size_t bodyCount() const noexcept { return bodies_.size(); }
    const ObjectPool<RigidBody>::Stats& poolStats() const noexcept { return pool_.stats(); }
    void reserveBodies(std::size_t n);                 // havuzu ve listeleri önceden büyüt
    const std::vector<std::unique_ptr<ForceGenerator>>& forces() const noexcept { return forces_; }
    const std::vector<Contact>& contacts() const noexcept { return contacts_; }
    const StepStats& lastStats() const noexcept { return stats_; }
    ImpulseSolver& solver() noexcept { return solver_; }

    float totalEnergy() const;

private:
    void applyForces(float dt);
    void findCandidatePairs();
    void narrowPhase();
    void matchPreviousContacts();
    void computeEnergy();

    ObjectPool<RigidBody> pool_;                       // sahiplik: sabit adresli bloklar
    std::vector<RigidBody*> bodies_;                   // etkin cisimler (sahipsiz görünüm)
    std::vector<std::unique_ptr<ForceGenerator>> forces_;
    ImpulseSolver solver_;
    std::unique_ptr<BroadPhase> broadPhase_{std::make_unique<QuadTreeBroadPhase>()};

    std::vector<BodyPair> pairs_;
    unsigned nextId_{0};
    std::vector<Contact> contacts_;
    std::vector<Contact> previousContacts_;            // warm starting için geçen adımın temasları
    StepStats stats_;
};

} // namespace aether
