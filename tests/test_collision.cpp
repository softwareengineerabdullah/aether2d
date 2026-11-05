#include <cmath>
#include <memory>
#include <vector>

#include "TestFramework.hpp"
#include "aether/collision/BoxCollider.hpp"
#include "aether/collision/CircleCollider.hpp"
#include "aether/collision/PolygonCollider.hpp"
#include "aether/dynamics/RigidBody.hpp"

using namespace aether;

namespace {

constexpr float PI = 3.14159265358979f;

template <typename T>
T placed(T shape, Vector2D pos, float angle = 0.0f) {
    shape.setTransform({pos, angle});
    return shape;
}

} // namespace

// ---- Daire - Daire ----

TEST(DoubleDispatch, daire_daire_carpisir) {
    const auto a = placed(CircleCollider(1.0f), {0, 0});
    const auto b = placed(CircleCollider(1.0f), {1.5f, 0});
    const CollisionManifold m = a.checkCollision(b);
    CHECK(m.colliding);
    CHECK(m.normal == Vector2D(1.0f, 0.0f));           // A'dan B'ye
    CHECK_NEAR(m.penetration, 0.5, 1e-5);
}

TEST(DoubleDispatch, daire_daire_ayrik) {
    const auto a = placed(CircleCollider(1.0f), {0, 0});
    const auto b = placed(CircleCollider(1.0f), {2.01f, 0});
    CHECK(!a.checkCollision(b).colliding);
}

// ---- Kutu - Kutu (SAT) ----

TEST(DoubleDispatch, kutu_kutu_eksen_hizali) {
    const auto a = placed(BoxCollider(2, 2), {0, 0});
    const auto b = placed(BoxCollider(2, 2), {0, 1.8f});
    const CollisionManifold m = a.checkCollision(b);
    CHECK(m.colliding);
    CHECK(m.normal == Vector2D(0.0f, 1.0f));
    CHECK_NEAR(m.penetration, 0.2, 1e-5);
}

TEST(DoubleDispatch, kutu_kutu_donuk_obb) {
    // 45° döndürülmüş kutunun köşesi (√2 ≈ 1.414) yanındaki kutuya giriyor
    const auto a = placed(BoxCollider(2, 2), {0, 0});
    const auto b = placed(BoxCollider(2, 2), {2.3f, 0}, PI / 4.0f);
    const CollisionManifold m = a.checkCollision(b);
    CHECK(m.colliding);
    CHECK(m.normal == Vector2D(1.0f, 0.0f));
    CHECK_NEAR(m.penetration, 1.0 + std::sqrt(2.0) - 2.3, 1e-4);
    // Aynı kutular AABB'leri örtüşse de SAT ile ayrık çıkabilir
    const auto c = placed(BoxCollider(2, 2), {2.5f, 0}, PI / 4.0f);
    CHECK(!a.checkCollision(c).colliding);
}

// ---- Daire - Kutu ----

TEST(DoubleDispatch, daire_kutu_kenardan) {
    const auto circle = placed(CircleCollider(1.0f), {0, 1.8f});
    const auto box = placed(BoxCollider(4, 2), {0, 0});
    const CollisionManifold m = circle.checkCollision(box);
    CHECK(m.colliding);
    CHECK(m.normal == Vector2D(0.0f, -1.0f));          // daireden kutuya: aşağı
    CHECK_NEAR(m.penetration, 0.2, 1e-5);
}

TEST(DoubleDispatch, daire_kutu_koseden) {
    const auto circle = placed(CircleCollider(1.0f), {1.5f, 1.5f});
    const auto box = placed(BoxCollider(2, 2), {0, 0});
    const CollisionManifold m = circle.checkCollision(box);
    CHECK(m.colliding);
    CHECK_NEAR(m.penetration, 1.0 - std::sqrt(0.5), 1e-5);
    CHECK(m.normal == Vector2D(-1.0f, -1.0f).normalized());
}

TEST(DoubleDispatch, daire_kutu_kose_disinda_ayrik) {
    // AABB'ler örtüşür ama köşeye uzaklık yarıçaptan büyük
    const auto circle = placed(CircleCollider(1.0f), {1.8f, 1.8f});
    const auto box = placed(BoxCollider(2, 2), {0, 0});
    CHECK(circle.computeAABB().overlaps(box.computeAABB()));
    CHECK(!circle.checkCollision(box).colliding);
}

TEST(DoubleDispatch, daire_kutunun_icinde) {
    const auto circle = placed(CircleCollider(0.5f), {0.0f, 0.8f});
    const auto box = placed(BoxCollider(4, 2), {0, 0});
    const CollisionManifold m = box.checkCollision(circle);
    CHECK(m.colliding);
    CHECK(m.normal == Vector2D(0.0f, 1.0f));           // kutudan daireye: en yakın yüz üst
    CHECK_NEAR(m.penetration, 0.5 + 0.2, 1e-5);
}

// ---- Çokgen ----

TEST(DoubleDispatch, cokgen_cokgen_sat) {
    const auto a = placed(PolygonCollider::regular(5, 1.0f), {0, 0});
    const auto b = placed(PolygonCollider::regular(3, 1.0f), {1.4f, 0}); // üçgenin sol kenarı x=0.9
    CHECK(a.checkCollision(b).colliding);
    const auto far = placed(PolygonCollider::regular(3, 1.0f), {3.0f, 0});
    CHECK(!a.checkCollision(far).colliding);
}

TEST(DoubleDispatch, cokgen_daire) {
    const auto hex = placed(PolygonCollider::regular(6, 1.0f), {0, 0});
    const auto circle = placed(CircleCollider(0.5f), {0, 1.2f});
    const CollisionManifold m = hex.checkCollision(circle);
    CHECK(m.colliding);
    CHECK(m.normal.y > 0.99f);                         // altıgenden daireye: yukarı
}

TEST(DoubleDispatch, cokgen_kutu) {
    const auto tri = placed(PolygonCollider({{-1, 0}, {1, 0}, {0, 1}}), {0, 0.9f});
    const auto ground = placed(BoxCollider(10, 2), {0, 0});
    const CollisionManifold m = tri.checkCollision(ground);
    CHECK(m.colliding);
    CHECK(m.normal == Vector2D(0.0f, -1.0f));
}

// ---- Simetri: A.check(B) ve B.check(A) aynı temas, ters normal ----

TEST(DoubleDispatch, tum_ciftlerde_normal_simetrisi) {
    std::vector<std::unique_ptr<Collider>> s;
    s.push_back(std::make_unique<CircleCollider>(1.0f));
    s.push_back(std::make_unique<BoxCollider>(2.0f, 1.5f));
    s.push_back(std::make_unique<PolygonCollider>(PolygonCollider::regular(5, 1.0f)));

    int pairs = 0;
    for (const auto& protoA : s) {
        for (const auto& protoB : s) {
            auto a = protoA->clone();                  // aynı tür çiftinde de iki ayrı nesne
            auto b = protoB->clone();
            a->setTransform({{0.0f, 0.0f}, 0.2f});
            b->setTransform({{1.2f, 0.4f}, -0.3f});
            const CollisionManifold ab = a->checkCollision(*b);
            const CollisionManifold ba = b->checkCollision(*a);
            CHECK(ab.colliding && ba.colliding);
            CHECK(ab.normal == -ba.normal);
            CHECK_NEAR(ab.penetration, ba.penetration, 1e-4);
            CHECK(ab.normal.dot(b->transform().position - a->transform().position) > 0.0f);
            ++pairs;
        }
    }
    CHECK(pairs == 9);                                 // 3 şekil × 3 şekil
}

TEST(DoubleDispatch, govde_uzerinden_cisim_cisim) {
    RigidBody ball(std::make_unique<CircleCollider>(0.5f), 1.0f);
    RigidBody ground(std::make_unique<BoxCollider>(20.0f, 1.0f), 0.0f);
    ball.setPosition({0.0f, 3.0f});
    ball.setVelocity({0.0f, -5.0f});

    int firstContactStep = -1;
    for (int i = 0; i < 120 && firstContactStep < 0; ++i) {
        ball.integrate(1.0f / 60.0f);
        if (ball.collider()->checkCollision(*ground.collider()).colliding) firstContactStep = i;
    }
    // y = 3 - 5t, temas y ≤ 1.0 iken: t ≈ 0.4 s ≈ 24. adım
    CHECK(firstContactStep >= 22 && firstContactStep <= 25);
}
