#include <cstdint>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "AllocCounter.hpp"
#include "TestFramework.hpp"
#include "aether/Aether2D.hpp"

using namespace aether;

namespace {

struct Tracked {
    static int alive;
    int value;
    explicit Tracked(int v) : value(v) { ++alive; }
    ~Tracked() { --alive; }
    Tracked(const Tracked&) = delete;
    Tracked& operator=(const Tracked&) = delete;
};
int Tracked::alive = 0;

struct Throwing {
    explicit Throwing(bool fail) {
        if (fail) throw InvalidPhysicsParameterException("yapici hatasi");
    }
};

struct alignas(32) Wide {
    float lanes[8];
};

} // namespace

TEST(ObjectPool, acquire_release_ve_yeniden_kullanim) {
    ObjectPool<Tracked, 4> pool;
    Tracked* a = pool.acquire(1);
    Tracked* b = pool.acquire(2);
    CHECK(a->value == 1 && b->value == 2);
    CHECK(Tracked::alive == 2);
    pool.release(a);
    CHECK(Tracked::alive == 1);                        // yıkıcı çağrıldı
    Tracked* c = pool.acquire(3);
    CHECK(c == a);                                     // aynı yuva yeniden kullanıldı
    CHECK(pool.stats().reuses == 1);
    pool.releaseAll();
    CHECK(Tracked::alive == 0);
    CHECK(pool.size() == 0);
}

TEST(ObjectPool, bloklar_tasinmaz_isaretciler_gecerli_kalir) {
    ObjectPool<Tracked, 4> pool;
    std::vector<Tracked*> ptrs;
    for (int i = 0; i < 4; ++i) ptrs.push_back(pool.acquire(i));
    for (int i = 4; i < 40; ++i) pool.acquire(i);      // 9 yeni blok
    CHECK(pool.stats().chunks == 10);
    for (int i = 0; i < 4; ++i) CHECK(ptrs[static_cast<std::size_t>(i)]->value == i);
    CHECK(pool.owns(ptrs[0]));
    Tracked outside(99);
    CHECK(!pool.owns(&outside));
    pool.releaseAll();
}

TEST(ObjectPool, forEach_yalnizca_canlilari_gezer) {
    ObjectPool<Tracked, 8> pool;
    std::vector<Tracked*> p;
    for (int i = 0; i < 10; ++i) p.push_back(pool.acquire(i));
    for (int i = 0; i < 10; i += 2) pool.release(p[static_cast<std::size_t>(i)]);
    int sum = 0, n = 0;
    pool.forEach([&](Tracked& t) {
        sum += t.value;
        ++n;
    });
    CHECK(n == 5);
    CHECK(sum == 1 + 3 + 5 + 7 + 9);
    CHECK(pool.stats().peak == 10);
    pool.releaseAll();
}

TEST(ObjectPool, yapici_atarsa_yuva_kaybolmaz) {
    ObjectPool<Throwing, 2> pool;
    CHECK_THROWS(pool.acquire(true), InvalidPhysicsParameterException);
    CHECK(pool.size() == 0);
    pool.acquire(false);
    pool.acquire(false);
    CHECK(pool.stats().chunks == 1);                   // başarısız deneme yuva harcamadı
}

TEST(ObjectPool, hizalama_korunur) {
    ObjectPool<Wide, 3> pool;
    for (int i = 0; i < 7; ++i) {
        const Wide* w = pool.acquire();
        CHECK(reinterpret_cast<std::uintptr_t>(w) % alignof(Wide) == 0);
    }
}

TEST(ObjectPool, isinmadan_sonra_bellek_ayirmaz) {
    ObjectPool<Tracked, 64> pool;
    pool.reserve(128);
    std::vector<Tracked*> p;
    p.reserve(128);
    const alloc_counter::Scope scope;
    for (int round = 0; round < 50; ++round) {
        for (int i = 0; i < 128; ++i) p.push_back(pool.acquire(i));
        for (Tracked* t : p) pool.release(t);
        p.clear();
    }
    CHECK(scope.count() == 0);
}

// ---------------------------------------------------------------- Dar faz & dünya

TEST(Bellek, sayac_gercekten_sayar) {
    // Kontrol deneyi: sıfır sonuçların sayaç bozukluğundan gelmediğini gösterir
    const alloc_counter::Scope scope;
    auto v = std::make_unique<std::vector<int>>(100);
    CHECK(scope.count() == 2);                         // vector nesnesi + 100 int'lik dizi
    CHECK(scope.byteCount() >= 100 * sizeof(int));
}

TEST(Bellek, dar_faz_heap_kullanmaz) {
    PolygonCollider pent = PolygonCollider::regular(5, 1.0f);
    PolygonCollider hex = PolygonCollider::regular(6, 1.0f);
    BoxCollider box(1.5f, 1.0f);
    CircleCollider circle(0.8f);
    pent.setTransform({{0.0f, 0.0f}, 0.2f});
    hex.setTransform({{1.2f, 0.4f}, 0.0f});
    box.setTransform({{0.5f, -1.0f}, 0.7f});
    circle.setTransform({{-0.9f, 0.3f}, 0.0f});
    const Collider* shapes[] = {&pent, &hex, &box, &circle};

    int hits = 0;
    const alloc_counter::Scope scope;
    for (int r = 0; r < 100; ++r)
        for (const Collider* a : shapes)
            for (const Collider* b : shapes)
                if (a != b && a->checkCollision(*b).colliding) ++hits;
    CHECK(scope.count() == 0);
    CHECK(hits > 0);
}

TEST(Bellek, cokgen_kose_ust_siniri) {
    CHECK(PolygonCollider::regular(16, 1.0f).localVertices().size() == 16);
    CHECK_THROWS(PolygonCollider::regular(17, 1.0f), InvalidPhysicsParameterException);
}

TEST(Bellek, kararli_durumda_step_bellek_ayirmaz) {
    PhysicsWorld w;
    w.addForce<GravityGenerator>();
    BodyDef g;
    g.collider = std::make_unique<BoxCollider>(40.0f, 2.0f);
    g.mass = 0.0f;
    g.position = {0.0f, -1.0f};
    w.createBody(std::move(g));
    std::mt19937 rng(9u);
    std::uniform_real_distribution<float> x(-15.0f, 15.0f), y(1.0f, 20.0f), s(0.3f, 0.7f);
    for (int i = 0; i < 300; ++i) {
        BodyDef d;
        if (i % 3 == 0) d.collider = std::make_unique<CircleCollider>(s(rng));
        else if (i % 3 == 1) d.collider = std::make_unique<BoxCollider>(s(rng) * 2, s(rng) * 2);
        else d.collider = std::make_unique<PolygonCollider>(PolygonCollider::regular(6, s(rng)));
        d.position = {x(rng), y(rng)};
        w.createBody(std::move(d));
    }
    for (int i = 0; i < 600; ++i) w.step(1.0f / 120.0f);   // ısınma: yığın otursun, kapasiteler büyüsün

    const alloc_counter::Scope scope;
    for (int i = 0; i < 120; ++i) w.step(1.0f / 120.0f);
    CHECK(scope.count() == 0);
    CHECK(w.lastStats().contacts > 200);
}

TEST(Bellek, govde_olustur_sil_havuzu_yeniden_kullanir) {
    PhysicsWorld w;
    w.reserveBodies(64);
    std::vector<RigidBody*> live;
    for (int round = 0; round < 20; ++round) {
        for (int i = 0; i < 50; ++i) {
            BodyDef d;
            d.collider = std::make_unique<CircleCollider>(0.5f);
            d.position = {static_cast<float>(i) * 2.0f, 0.0f};
            live.push_back(w.createBody(std::move(d)));
        }
        for (RigidBody* b : live) w.destroyBody(b);
        live.clear();
    }
    CHECK(w.bodyCount() == 0);
    CHECK(w.poolStats().chunks == 1);                  // 1000 cisim, tek blok
    CHECK(w.poolStats().reuses == 950);
}
