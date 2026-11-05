#pragma once

#include <utility>
#include <vector>

#include "aether/core/QuadTree.hpp"

namespace aether {

class RigidBody;

using BodyPair = std::pair<RigidBody*, RigidBody*>;

// Geniş faz (broad-phase) stratejisi: AABB'si örtüşen aday çiftleri üretir.
// PhysicsWorld hangi stratejiyle çalıştığını bilmez (Strateji deseni); böylece
// iki yöntem aynı sahnede birebir karşılaştırılabilir.
class BroadPhase {
public:
    virtual ~BroadPhase() = default;

    // out önce temizlenir. İki statik cisimden oluşan çiftler üretilmez.
    virtual void computePairs(const std::vector<RigidBody*>& bodies, std::vector<BodyPair>& out) = 0;
    virtual const char* name() const = 0;

    long lastTests() const noexcept { return tests_; }  // son çağrıdaki AABB karşılaştırma sayısı

    // Telemetri: hiyerarşik yöntemler kendi yapılarını raporlar (düz tarama için 0)
    virtual int structureDepth() const { return 0; }
    virtual int structureNodes() const { return 0; }

protected:
    BroadPhase() = default;
    long tests_{0};
};

// Her çifti dener: N·(N−1)/2 karşılaştırma, O(N²).
class BruteForceBroadPhase final : public BroadPhase {
public:
    void computePairs(const std::vector<RigidBody*>& bodies, std::vector<BodyPair>& out) override;
    const char* name() const override { return "BruteForce"; }

private:
    std::vector<AABB> boxes_;
};

// Her adımda cisimlerin kapsayıcı kutusu üzerinde QuadTree kurar ve yalnızca
// aynı/ata düğümlerdeki çiftleri dener: ortalama O(N log N).
class QuadTreeBroadPhase final : public BroadPhase {
public:
    explicit QuadTreeBroadPhase(const QuadTree::Settings& s = QuadTree::Settings{});

    void computePairs(const std::vector<RigidBody*>& bodies, std::vector<BodyPair>& out) override;
    const char* name() const override { return "QuadTree"; }
    int structureDepth() const override { return tree_.depth(); }
    int structureNodes() const override { return tree_.nodeCount(); }

    const QuadTree& tree() const noexcept { return tree_; }

private:
    QuadTree tree_;
    std::vector<AABB> boxes_;
};

} // namespace aether
