#include "aether/collision/BroadPhase.hpp"

#include <cmath>

#include "aether/collision/Collider.hpp"
#include "aether/dynamics/RigidBody.hpp"

namespace aether {

void BruteForceBroadPhase::computePairs(const std::vector<RigidBody*>& bodies, std::vector<BodyPair>& out) {
    out.clear();
    tests_ = 0;
    boxes_.clear();
    for (RigidBody* b : bodies) boxes_.push_back(b->collider()->computeAABB());

    for (std::size_t i = 0; i < bodies.size(); ++i) {
        for (std::size_t j = i + 1; j < bodies.size(); ++j) {
            ++tests_;
            if (bodies[i]->isStatic() && bodies[j]->isStatic()) continue;
            if (boxes_[i].overlaps(boxes_[j])) out.emplace_back(bodies[i], bodies[j]);
        }
    }
}

QuadTreeBroadPhase::QuadTreeBroadPhase(const QuadTree::Settings& s) : tree_({{0, 0}, {1, 1}}, s) {}

void QuadTreeBroadPhase::computePairs(const std::vector<RigidBody*>& bodies, std::vector<BodyPair>& out) {
    out.clear();
    tests_ = 0;
    if (bodies.empty()) return;

    // Ağacın sınırı: tüm cisimlerin kapsayıcı kutusu (dünya sınırsız olabilir)
    boxes_.clear();
    for (RigidBody* b : bodies) boxes_.push_back(b->collider()->computeAABB());
    AABB world = boxes_.front();
    for (const AABB& box : boxes_) {
        world.min.x = std::fmin(world.min.x, box.min.x);
        world.min.y = std::fmin(world.min.y, box.min.y);
        world.max.x = std::fmax(world.max.x, box.max.x);
        world.max.y = std::fmax(world.max.y, box.max.y);
    }

    // En küçük hücre ≈ ortalama nesne boyutunun iki katı (bkz. QuadTreeSettings)
    float meanExtent = 0.0f;
    for (const AABB& box : boxes_) meanExtent += std::fmax(box.max.x - box.min.x, box.max.y - box.min.y);
    tree_.setMinCellSize(2.0f * meanExtent / static_cast<float>(boxes_.size()));

    tree_.reset(world);
    for (std::size_t i = 0; i < bodies.size(); ++i) {
        tree_.insert(static_cast<int>(i), boxes_[i]);
    }
    tree_.forEachPair([&](int a, int b) {
        RigidBody* ba = bodies[static_cast<std::size_t>(a)];
        RigidBody* bb = bodies[static_cast<std::size_t>(b)];
        if (ba->isStatic() && bb->isStatic()) return;
        out.emplace_back(ba, bb);
    });
    tests_ = tree_.lastPairTests();
}

} // namespace aether
