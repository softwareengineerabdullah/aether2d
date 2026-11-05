#include "aether/core/QuadTree.hpp"

#include "aether/core/Exceptions.hpp"

namespace aether {

namespace {
constexpr bool containsBox(const AABB& outer, const AABB& inner) {
    return inner.min.x >= outer.min.x && inner.max.x <= outer.max.x && inner.min.y >= outer.min.y &&
           inner.max.y <= outer.max.y;
}
} // namespace

QuadTree::QuadTree(const AABB& bounds, const Settings& s) : settings_(s) {
    if (s.capacity < 1) throw InvalidPhysicsParameterException("capacity", static_cast<float>(s.capacity), "en az 1");
    if (s.maxDepth < 0) throw InvalidPhysicsParameterException("maxDepth", static_cast<float>(s.maxDepth), "negatif olamaz");
    reset(bounds);
}

void QuadTree::clear() {
    reset(bounds());
}

void QuadTree::reset(const AABB& bounds) {
    nodes_.clear();
    items_.clear();
    entries_.clear();
    outside_.clear();
    Node root;
    root.bounds = bounds;
    nodes_.push_back(root);
    maxDepthUsed_ = 0;
}

void QuadTree::insert(int id, const AABB& box) {
    const bool outside = !containsBox(bounds(), box);
    items_.push_back({id, box, outside});
    const int index = static_cast<int>(items_.size()) - 1;
    if (outside) {
        outside_.push_back(index);
        return;
    }
    insertEntry(0, index);
}

void QuadTree::insertEntry(int nodeIndex, int itemIndex) {
    const AABB& box = item(itemIndex).box;
    if (node(nodeIndex).firstChild >= 0) {
        // İç düğüm: kutunun değdiği her çocuğa in (taşan nesne birden çok yaprağa girer)
        const int first = node(nodeIndex).firstChild;
        for (int c = 0; c < 4; ++c) {
            if (node(first + c).bounds.overlaps(box)) insertEntry(first + c, itemIndex);
        }
        return;
    }

    Node& n = nodes_[static_cast<std::size_t>(nodeIndex)];
    entries_.push_back({itemIndex, n.firstEntry});
    n.firstEntry = static_cast<int>(entries_.size()) - 1;
    ++n.entryCount;

    const Vector2D size = n.bounds.size();
    const bool roomToSplit = size.x * 0.5f >= settings_.minCellSize && size.y * 0.5f >= settings_.minCellSize;
    if (n.entryCount > settings_.capacity && n.depth < settings_.maxDepth && roomToSplit) split(nodeIndex);
}

void QuadTree::split(int nodeIndex) {
    const AABB b = node(nodeIndex).bounds;
    const int depth = node(nodeIndex).depth + 1;
    const Vector2D c = b.center();

    // KB, KD, GB, GD (kuzey = +y)
    const AABB quads[4] = {
        {{b.min.x, c.y}, {c.x, b.max.y}},
        {{c.x, c.y}, {b.max.x, b.max.y}},
        {{b.min.x, b.min.y}, {c.x, c.y}},
        {{c.x, b.min.y}, {b.max.x, c.y}},
    };
    const int first = static_cast<int>(nodes_.size());
    for (const AABB& q : quads) {
        Node child;
        child.bounds = q;
        child.depth = depth;
        nodes_.push_back(child);                       // dikkat: Node referansları burada geçersizleşebilir
    }
    if (depth > maxDepthUsed_) maxDepthUsed_ = depth;

    // Yaprağın kayıtlarını çocuklara dağıt. Eski kayıt hücreleri boşta kalır; ağaç
    // her karede baştan kurulduğundan bu israf bir sonraki reset() ile geri alınır.
    Node& n = nodes_[static_cast<std::size_t>(nodeIndex)];
    n.firstChild = first;
    int e = n.firstEntry;
    n.firstEntry = -1;
    n.entryCount = 0;
    while (e != -1) {
        const int next = entry(e).next;
        insertEntry(nodeIndex, entry(e).item);
        e = next;
    }
}

bool QuadTree::owns(const Node& n, const Vector2D& p) const {
    // Yarı açık aralık [min, max): komşu iki yaprağın ortak kenarındaki nokta yalnızca
    // birine aittir. Kökün dış (max) kenarı kapalı kabul edilir.
    const AABB& root = bounds();
    const bool inX = p.x >= n.bounds.min.x && (p.x < n.bounds.max.x || n.bounds.max.x >= root.max.x);
    const bool inY = p.y >= n.bounds.min.y && (p.y < n.bounds.max.y || n.bounds.max.y >= root.max.y);
    return inX && inY;
}

void QuadTree::query(const AABB& area, std::vector<int>& out) const {
    // Aynı nesne birden çok yaprakta olabilir: her sorguda yeni bir damga ile işaretle
    if (queryMark_.size() < items_.size()) queryMark_.resize(items_.size(), 0u);
    ++queryStamp_;
    queryNode(0, area, out);
    for (int i : outside_) {
        if (item(i).box.overlaps(area)) out.push_back(item(i).id);
    }
}

void QuadTree::queryNode(int nodeIndex, const AABB& area, std::vector<int>& out) const {
    const Node& n = node(nodeIndex);
    if (!n.bounds.overlaps(area)) return;
    if (n.firstChild >= 0) {
        for (int c = 0; c < 4; ++c) queryNode(n.firstChild + c, area, out);
        return;
    }
    for (int e = n.firstEntry; e != -1; e = entry(e).next) {
        const int i = entry(e).item;
        if (queryMark_[static_cast<std::size_t>(i)] == queryStamp_) continue;
        queryMark_[static_cast<std::size_t>(i)] = queryStamp_;
        if (item(i).box.overlaps(area)) out.push_back(item(i).id);
    }
}

} // namespace aether
