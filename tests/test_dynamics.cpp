#include <memory>

#include "TestFramework.hpp"
#include "aether/collision/BoxCollider.hpp"
#include "aether/collision/CircleCollider.hpp"
#include "aether/core/Exceptions.hpp"
#include "aether/dynamics/Material.hpp"
#include "aether/dynamics/RigidBody.hpp"

using namespace aether;

TEST(Material, gecerli_degerler) {
    const Material m{0.5f, 0.3f};
    CHECK_NEAR(m.restitution(), 0.5, 1e-6);
    CHECK_NEAR(m.friction(), 0.3, 1e-6);
}

TEST(Material, gecersiz_esneklik_reddedilir) {
    CHECK_THROWS(Material(1.5f, 0.3f), InvalidPhysicsParameterException);
    CHECK_THROWS(Material(-0.1f, 0.3f), InvalidPhysicsParameterException);
    Material m;
    CHECK_THROWS(m.setFriction(-1.0f), InvalidPhysicsParameterException);
    CHECK_NEAR(m.friction(), 0.5, 1e-6);               // hatalı değer durumu bozmaz
}

TEST(Material, standart_istisna_olarak_yakalanabilir) {
    CHECK_THROWS(Material(2.0f, 0.0f), std::invalid_argument);
}

TEST(RigidBody, kutle_ve_ters_kutle) {
    RigidBody b(std::make_unique<CircleCollider>(1.0f), 4.0f);
    CHECK_NEAR(b.mass(), 4.0, 1e-6);
    CHECK_NEAR(b.invMass(), 0.25, 1e-6);
    CHECK(!b.isStatic());
}

TEST(RigidBody, statik_cisim_invMass_sifir) {
    RigidBody ground(std::make_unique<BoxCollider>(10.0f, 1.0f), 0.0f);
    CHECK(ground.isStatic());
    CHECK_NEAR(ground.invMass(), 0.0, 0.0);
    CHECK_NEAR(ground.invInertia(), 0.0, 0.0);
    ground.applyForce({0.0f, -1000.0f});
    ground.integrate(0.1f);
    CHECK(ground.position() == Vector2D{});           // statik cisim hareket etmez
}

TEST(RigidBody, negatif_kutle_reddedilir) {
    CHECK_THROWS(RigidBody(std::make_unique<CircleCollider>(1.0f), -2.0f), InvalidPhysicsParameterException);
    RigidBody b(std::make_unique<CircleCollider>(1.0f), 1.0f);
    CHECK_THROWS(b.setMass(-5.0f), InvalidPhysicsParameterException);
    CHECK_NEAR(b.mass(), 1.0, 1e-6);
}

TEST(RigidBody, eylemsizlik_momenti_sekilden_gelir) {
    RigidBody disk(std::make_unique<CircleCollider>(2.0f), 3.0f);
    CHECK_NEAR(disk.inertia(), 0.5 * 3.0 * 4.0, 1e-5); // ½ m r²
    RigidBody box(std::make_unique<BoxCollider>(2.0f, 4.0f), 6.0f);
    CHECK_NEAR(box.inertia(), 6.0 * (4.0 + 16.0) / 12.0, 1e-5);
    box.setMass(12.0f);                                // kütle değişince I da güncellenir
    CHECK_NEAR(box.inertia(), 20.0, 1e-5);
}

TEST(RigidBody, sabit_kuvvet_altinda_hiz) {
    RigidBody b(std::make_unique<CircleCollider>(1.0f), 2.0f);
    b.applyForce({4.0f, 0.0f});                        // a = F/m = 2
    b.integrate(0.5f);
    CHECK(b.acceleration() == Vector2D(2.0f, 0.0f));
    CHECK(b.velocity() == Vector2D(1.0f, 0.0f));
    CHECK(b.position() == Vector2D(0.5f, 0.0f));       // semi-implicit: x += v(t+dt)·dt
}

TEST(RigidBody, kuvvet_birikimi_her_adimda_sifirlanir) {
    RigidBody b(std::make_unique<CircleCollider>(1.0f), 1.0f);
    b.applyForce({1.0f, 0.0f});
    b.integrate(1.0f);
    b.integrate(1.0f);                                 // ikinci adımda kuvvet yok
    CHECK(b.velocity() == Vector2D(1.0f, 0.0f));
}

TEST(RigidBody, serbest_dusme_analitik_cozume_yakinsar) {
    const float g = -9.81f, dt = 1.0f / 240.0f;
    RigidBody b(std::make_unique<CircleCollider>(0.5f), 1.0f);
    b.setPosition({0.0f, 100.0f});
    const int steps = 240 * 2;                         // 2 saniye
    for (int i = 0; i < steps; ++i) {
        b.applyForce({0.0f, g * b.mass()});
        b.integrate(dt);
    }
    const double t = steps * dt;
    const double yExact = 100.0 + 0.5 * g * t * t;
    CHECK_NEAR(b.velocity().y, g * t, 1e-3);
    CHECK_NEAR(b.position().y, yExact, 0.06);          // Euler hatası O(dt)
}

TEST(RigidBody, kuvvet_noktadan_uygulaninca_tork_dogar) {
    RigidBody b(std::make_unique<BoxCollider>(2.0f, 2.0f), 1.0f);
    b.applyForceAtPoint({0.0f, 1.0f}, {1.0f, 0.0f});   // sağ kenardan yukarı → saat yönü tersi
    b.integrate(0.1f);
    CHECK(b.angularVelocity() > 0.0f);
    CHECK(b.angle() > 0.0f);
}

TEST(RigidBody, collider_cisimle_birlikte_hareket_eder) {
    RigidBody b(std::make_unique<CircleCollider>(1.0f), 1.0f);
    b.setVelocity({2.0f, 0.0f});
    b.integrate(1.0f);
    CHECK(b.collider()->transform().position == Vector2D(2.0f, 0.0f));
}

TEST(RigidBody, kinetik_enerji) {
    RigidBody b(std::make_unique<CircleCollider>(1.0f), 2.0f);
    b.setVelocity({3.0f, 4.0f});
    CHECK_NEAR(b.kineticEnergy(), 0.5 * 2.0 * 25.0, 1e-4);
}

TEST(RigidBody, gecersiz_zaman_adimi) {
    RigidBody b(std::make_unique<CircleCollider>(1.0f), 1.0f);
    CHECK_THROWS(b.integrate(0.0f), InvalidPhysicsParameterException);
    CHECK_THROWS(b.integrate(-0.016f), InvalidPhysicsParameterException);
}
