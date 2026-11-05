#include <algorithm>
#include <memory>
#include <random>
#include <set>
#include <utility>
#include <vector>

#include "TestFramework.hpp"
#include "aether/Aether2D.hpp"

using namespace aether;

namespace {

std::vector<AABB> randomBoxes(int n, float worldSize, float maxSize, unsigned seed) {
    std::mt19937 rng(seed);
    std::uniform_real_distribution<float> pos(0.0f, worldSize);
    std::uniform_real_distribution<float> size(0.1f, maxSize);
    std::vector<AABB> boxes;
    for (int i = 0; i < n; ++i) {
        const Vector2D p{pos(rng), pos(rng)};
        const Vector2D s{size(rng), size(rng)};
        boxes.push_back({p, p + s});
    }
    return boxes;
}

std::set<std::pair<int, int>> bruteForcePairs(const std::vector<AABB>& boxes) {
    std::set<std::pair<int, int>> pairs;
    for (int i = 0; i < static_cast<int>(boxes.size()); ++i)
        for (int j = i + 1; j < static_cast<int>(boxes.size()); ++j)
            if (boxes[static_cast<std::size_t>(i)].overlaps(boxes[static_cast<std::size_t>(j)])) pairs.insert({i, j});
    return pairs;
}

} // namespace

TEST(QuadTree, kapasite_asilinca_bolunur) {
    QuadTree::Settings s;
    s.capacity = 4;
    QuadTree t({{0, 0}, {100, 100}}, s);
    for (int i = 0; i < 4; ++i) t.insert(i, {{10.0f * i + 1, 1}, {10.0f * i + 2, 2}});
    CHECK(t.nodeCount() == 1);
    t.insert(4, {{60, 60}, {61, 61}});                 // 5. nesne → bölünme
    CHECK(t.nodeCount() == 5);
    CHECK(t.depth() >= 1);
}

TEST(QuadTree, sinira_tasan_nesne_her_yapraga_girer_cift_bir_kez_sayilir) {
    QuadTree::Settings s;
    s.capacity = 1;
    QuadTree t({{0, 0}, {100, 100}}, s);
    t.insert(0, {{10, 10}, {11, 11}});
    t.insert(1, {{80, 80}, {81, 81}});
    t.insert(2, {{45, 45}, {55, 55}});                 // merkezde: dört çeyreğe de taşar
    t.insert(3, {{48, 48}, {52, 52}});                 // o da dört çeyrekte; 2 ile örtüşür
    CHECK(t.entryCount() > t.itemCount());             // taşan nesneler birden çok kayıt
    std::vector<int> found;
    t.query({{49, 49}, {51, 51}}, found);
    std::sort(found.begin(), found.end());
    CHECK(found == std::vector<int>({2, 3}));          // query tekrarsız
    int pairs = 0;
    t.forEachPair([&](int a, int b) {
        ++pairs;
        CHECK(std::min(a, b) == 2 && std::max(a, b) == 3);
    });
    CHECK(pairs == 1);                                 // dört ortak yaprak, tek rapor
}

TEST(QuadTree, en_kucuk_hucre_siniri_derinligi_keser) {
    QuadTree::Settings s;
    s.capacity = 2;
    s.minCellSize = 10.0f;
    QuadTree t({{0, 0}, {100, 100}}, s);
    for (int i = 0; i < 50; ++i) t.insert(i, {{50, 50}, {51, 51}});   // hepsi aynı noktada
    CHECK(t.depth() <= 3);                             // 100 → 50 → 25 → 12.5; 6.25 < 10 bölünmez
    int pairs = 0;
    t.forEachPair([&](int, int) { ++pairs; });
    CHECK(pairs == 50 * 49 / 2);
}

TEST(QuadTree, sorgu_naif_taramayla_ayni) {
    const auto boxes = randomBoxes(2000, 500.0f, 6.0f, 7u);
    QuadTree t({{0, 0}, {506, 506}});
    for (int i = 0; i < static_cast<int>(boxes.size()); ++i) t.insert(i, boxes[static_cast<std::size_t>(i)]);

    const AABB areas[] = {{{0, 0}, {50, 50}}, {{240, 240}, {260, 260}}, {{100, 400}, {300, 410}}};
    for (const AABB& area : areas) {
        std::vector<int> found;
        t.query(area, found);
        std::vector<int> expected;
        for (int i = 0; i < static_cast<int>(boxes.size()); ++i)
            if (boxes[static_cast<std::size_t>(i)].overlaps(area)) expected.push_back(i);
        std::sort(found.begin(), found.end());
        CHECK(found == expected);
    }
}

TEST(QuadTree, cift_listesi_brute_force_ile_birebir) {
    const auto boxes = randomBoxes(3000, 400.0f, 5.0f, 42u);
    QuadTree t({{0, 0}, {405, 405}});
    for (int i = 0; i < static_cast<int>(boxes.size()); ++i) t.insert(i, boxes[static_cast<std::size_t>(i)]);

    std::set<std::pair<int, int>> got;
    int calls = 0;
    t.forEachPair([&](int a, int b) {
        ++calls;
        got.insert({std::min(a, b), std::max(a, b)});
    });
    const auto expected = bruteForcePairs(boxes);
    CHECK(got == expected);
    CHECK(calls == static_cast<int>(expected.size()));  // her çift tam bir kez
    // 3000 nesnede brute-force 4.498.500 karşılaştırma yapar
    CHECK(t.lastPairTests() < 3000L * 2999L / 2L / 20L);
}

TEST(QuadTree, kok_sinirlari_disindaki_nesneler) {
    QuadTree t({{0, 0}, {10, 10}});
    t.insert(0, {{-5, -5}, {-4, -4}});                 // tamamen dışarıda
    t.insert(1, {{-4.5f, -4.5f}, {-3, -3}});
    int pairs = 0;
    t.forEachPair([&](int, int) { ++pairs; });
    CHECK(pairs == 1);
}

TEST(QuadTree, temizleme_ve_yeniden_kurma) {
    QuadTree t({{0, 0}, {100, 100}});
    const auto boxes = randomBoxes(500, 100.0f, 2.0f, 3u);
    for (int i = 0; i < 500; ++i) t.insert(i, boxes[static_cast<std::size_t>(i)]);
    CHECK(t.itemCount() == 500);
    t.reset({{0, 0}, {50, 50}});
    CHECK(t.itemCount() == 0);
    CHECK(t.nodeCount() == 1);
    CHECK(t.bounds().max == Vector2D(50.0f, 50.0f));
}

TEST(QuadTree, gecersiz_ayarlar) {
    QuadTree::Settings s;
    s.capacity = 0;
    CHECK_THROWS(QuadTree({{0, 0}, {1, 1}}, s), InvalidPhysicsParameterException);
}

// ---------------------------------------------------------------- BroadPhase stratejileri

namespace {

void buildPile(PhysicsWorld& w, int n, unsigned seed) {
    w.addForce<GravityGenerator>();
    BodyDef g;
    g.collider = std::make_unique<BoxCollider>(60.0f, 2.0f);
    g.mass = 0.0f;
    g.position = {0.0f, -1.0f};
    w.createBody(std::move(g));
    std::mt19937 rng(seed);
    std::uniform_real_distribution<float> x(-25.0f, 25.0f), y(1.0f, 40.0f), s(0.3f, 0.8f);
    for (int i = 0; i < n; ++i) {
        BodyDef d;
        if (i % 3 == 0) d.collider = std::make_unique<BoxCollider>(s(rng) * 2, s(rng) * 2);
        else if (i % 3 == 1) d.collider = std::make_unique<CircleCollider>(s(rng));
        else d.collider = std::make_unique<PolygonCollider>(PolygonCollider::regular(5, s(rng)));
        d.position = {x(rng), y(rng)};
        w.createBody(std::move(d));
    }
}

} // namespace

TEST(BroadPhase, iki_strateji_ayni_aday_ciftleri_bulur) {
    PhysicsWorld w;
    buildPile(w, 400, 11u);
    for (int i = 0; i < 120; ++i) w.step(1.0f / 120.0f);   // yığın oluşsun

    BruteForceBroadPhase brute;
    QuadTreeBroadPhase quad;
    std::vector<BodyPair> pb, pq;
    brute.computePairs(w.bodies(), pb);
    quad.computePairs(w.bodies(), pq);
    auto norm = [](std::vector<BodyPair>& v) {
        for (auto& p : v) if (std::less<RigidBody*>()(p.second, p.first)) std::swap(p.first, p.second);
        std::sort(v.begin(), v.end());
    };
    norm(pb);
    norm(pq);
    CHECK(!pb.empty());
    CHECK(pb == pq);
    CHECK(quad.lastTests() < brute.lastTests() / 5);
}

TEST(BroadPhase, strateji_degisince_simulasyon_birebir_ayni) {
    // Temaslar adım içinde sıralandığı için çözüm sırası stratejiden bağımsızdır;
    // iki dünya aynı başlangıçtan bit bit aynı sonuca ulaşmalıdır.
    PhysicsWorld a, b;
    a.setBroadPhase(std::make_unique<BruteForceBroadPhase>());
    b.setBroadPhase(std::make_unique<QuadTreeBroadPhase>());
    buildPile(a, 150, 5u);
    buildPile(b, 150, 5u);
    for (int i = 0; i < 240; ++i) {
        a.step(1.0f / 120.0f);
        b.step(1.0f / 120.0f);
    }
    bool identical = true;
    for (std::size_t i = 0; i < a.bodyCount(); ++i) {
        identical = identical && a.bodies()[i]->position().x == b.bodies()[i]->position().x &&
                    a.bodies()[i]->position().y == b.bodies()[i]->position().y &&
                    a.bodies()[i]->angle() == b.bodies()[i]->angle();
    }
    CHECK(identical);
    CHECK(std::string(a.broadPhase().name()) == "BruteForce");
    CHECK(b.lastStats().treeDepth > 0);
}

TEST(BroadPhase, bos_strateji_reddedilir) {
    PhysicsWorld w;
    CHECK_THROWS(w.setBroadPhase(nullptr), InvalidPhysicsParameterException);
}
