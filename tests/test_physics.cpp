#include <cmath>
#include <memory>

#include "TestFramework.hpp"
#include "aether/Aether2D.hpp"

using namespace aether;

namespace {

constexpr float PI = 3.14159265358979f;
constexpr float DT = 1.0f / 120.0f;

Contact makeContact(RigidBody& a, RigidBody& b) {
    return {&a, &b, a.collider()->checkCollision(*b.collider())};
}

RigidBody* addGround(PhysicsWorld& w, float mu = 0.5f, float e = 0.0f) {
    BodyDef g;
    g.collider = std::make_unique<BoxCollider>(100.0f, 2.0f);
    g.mass = 0.0f;
    g.material = Material(e, mu);
    g.position = {0.0f, -1.0f};                        // üst yüzey y = 0
    return w.createBody(std::move(g));
}

RigidBody* addBox(PhysicsWorld& w, Vector2D pos, float size = 1.0f, float mu = 0.5f, float e = 0.0f) {
    BodyDef d;
    d.collider = std::make_unique<BoxCollider>(size, size);
    d.mass = 1.0f;
    d.material = Material(e, mu);
    d.position = pos;
    return w.createBody(std::move(d));
}

} // namespace

// ---------------------------------------------------------------- ImpulseSolver

TEST(ImpulseSolver, esit_kutle_tam_esnek_hizlar_yer_degistirir) {
    RigidBody a(std::make_unique<CircleCollider>(1.0f), 1.0f, Material(1.0f, 0.0f));
    RigidBody b(std::make_unique<CircleCollider>(1.0f), 1.0f, Material(1.0f, 0.0f));
    a.setPosition({0.0f, 0.0f});
    b.setPosition({1.9f, 0.0f});
    a.setVelocity({2.0f, 0.0f});
    b.setVelocity({-2.0f, 0.0f});
    Contact c = makeContact(a, b);
    ImpulseSolver().solve(c);
    CHECK(a.velocity() == Vector2D(-2.0f, 0.0f));
    CHECK(b.velocity() == Vector2D(2.0f, 0.0f));
}

TEST(ImpulseSolver, tam_esnek_olmayan_carpismada_ortak_hiz) {
    RigidBody a(std::make_unique<CircleCollider>(1.0f), 1.0f, Material(0.0f, 0.0f));
    RigidBody b(std::make_unique<CircleCollider>(1.0f), 1.0f, Material(0.0f, 0.0f));
    b.setPosition({1.9f, 0.0f});
    a.setVelocity({4.0f, 0.0f});
    Contact c = makeContact(a, b);
    ImpulseSolver().solve(c);
    CHECK(a.velocity() == Vector2D(2.0f, 0.0f));
    CHECK(b.velocity() == Vector2D(2.0f, 0.0f));
}

TEST(ImpulseSolver, momentum_korunur_ve_bagil_hiz_e_ile_olceklenir) {
    RigidBody a(std::make_unique<CircleCollider>(1.0f), 1.0f, Material(0.5f, 0.0f));
    RigidBody b(std::make_unique<CircleCollider>(1.0f), 3.0f, Material(0.5f, 0.0f));
    b.setPosition({1.9f, 0.0f});
    a.setVelocity({6.0f, 0.0f});
    b.setVelocity({-2.0f, 0.0f});
    const Vector2D p0 = a.velocity() * a.mass() + b.velocity() * b.mass();
    const float rel0 = (b.velocity() - a.velocity()).x;
    Contact c = makeContact(a, b);
    ImpulseSolver().solve(c);
    const Vector2D p1 = a.velocity() * a.mass() + b.velocity() * b.mass();
    CHECK(p0 == p1);
    CHECK_NEAR((b.velocity() - a.velocity()).x, -0.5 * rel0, 1e-4);
}

TEST(ImpulseSolver, statik_duvar_hizi_yansitir) {
    RigidBody ball(std::make_unique<CircleCollider>(0.5f), 2.0f, Material(0.8f, 0.0f));
    RigidBody wall(std::make_unique<BoxCollider>(1.0f, 10.0f), 0.0f, Material(1.0f, 0.0f));
    wall.setPosition({1.0f, 0.0f});
    ball.setPosition({0.05f, 0.0f});
    ball.setVelocity({5.0f, 0.0f});
    Contact c = makeContact(ball, wall);
    ImpulseSolver().solve(c);
    CHECK_NEAR(ball.velocity().x, -4.0, 1e-4);         // e = min(0.8, 1.0)
    CHECK(wall.velocity() == Vector2D{});
}

TEST(ImpulseSolver, ayrilan_cisimlere_itme_uygulanmaz) {
    RigidBody a(std::make_unique<CircleCollider>(1.0f), 1.0f);
    RigidBody b(std::make_unique<CircleCollider>(1.0f), 1.0f);
    b.setPosition({1.9f, 0.0f});
    a.setVelocity({-1.0f, 0.0f});                      // a zaten uzaklaşıyor
    Contact c = makeContact(a, b);
    ImpulseSolver().solve(c);
    CHECK(a.velocity() == Vector2D(-1.0f, 0.0f));
}

TEST(ImpulseSolver, konumsal_duzeltme_kutleyle_ters_orantili) {
    RigidBody a(std::make_unique<CircleCollider>(1.0f), 1.0f);
    RigidBody b(std::make_unique<CircleCollider>(1.0f), 3.0f);
    b.setPosition({1.0f, 0.0f});                       // 1.0 m iç içe
    Contact c = makeContact(a, b);
    ImpulseSolver::Settings s;
    s.correctionPercent = 1.0f;
    s.penetrationSlop = 0.0f;
    ImpulseSolver(s).positionalCorrection(c);
    CHECK_NEAR(-a.position().x, 0.75, 1e-4);           // hafif cisim 3 kat fazla itilir
    CHECK_NEAR(b.position().x - 1.0f, 0.25, 1e-4);
    CHECK_NEAR(b.position().x - a.position().x, 2.0, 1e-4);
}

TEST(ImpulseSolver, gecersiz_ayarlar) {
    ImpulseSolver::Settings s;
    s.iterations = 0;
    CHECK_THROWS(ImpulseSolver{s}, InvalidPhysicsParameterException);
    s = {};
    s.correctionPercent = 1.5f;
    CHECK_THROWS(ImpulseSolver{s}, InvalidPhysicsParameterException);
}

TEST(Clipping, yuz_yuze_temasta_iki_nokta) {
    BoxCollider ground(10.0f, 2.0f);
    BoxCollider box(2.0f, 2.0f);
    ground.setTransform({{0.0f, -1.0f}, 0.0f});
    box.setTransform({{0.0f, 0.95f}, 0.0f});
    const CollisionManifold m = box.checkCollision(ground);
    CHECK(m.colliding);
    CHECK(m.contactCount == 2);
    CHECK_NEAR(m.penetration, 0.05, 1e-5);
    CHECK_NEAR(std::fabs(m.contacts[0].x - m.contacts[1].x), 2.0, 1e-4);   // kutunun iki alt köşesi
}

TEST(Clipping, koseden_temasta_tek_nokta) {
    BoxCollider ground(10.0f, 2.0f);
    BoxCollider box(2.0f, 2.0f);
    ground.setTransform({{0.0f, -1.0f}, 0.0f});
    box.setTransform({{0.0f, std::sqrt(2.0f) - 0.1f}, PI / 4.0f});
    const CollisionManifold m = box.checkCollision(ground);
    CHECK(m.colliding);
    CHECK(m.contactCount == 1);
    CHECK_NEAR(m.contacts[0].x, 0.0, 1e-4);
}

// ---------------------------------------------------------------- Kuvvetler

TEST(Forces, yercekimi_statik_cisme_etki_etmez) {
    PhysicsWorld w;
    w.addForce<GravityGenerator>(Vector2D{0.0f, -10.0f});
    RigidBody* ground = addGround(w);
    w.step(DT);
    CHECK(ground->velocity() == Vector2D{});
    CHECK(ground->position() == Vector2D(0.0f, -1.0f));
}

TEST(Forces, yay_periyodu_hooke) {
    PhysicsWorld w;
    BodyDef d;
    d.collider = std::make_unique<CircleCollider>(0.1f);
    d.mass = 2.0f;
    d.position = {1.0f, 0.0f};                         // denge noktasından 1 m uzakta
    RigidBody* body = w.createBody(std::move(d));
    w.addForce<SpringForceGenerator>(body, Vector2D{0.0f, 0.0f}, 50.0f, 0.0f);

    // x = cos(ωt), ω = √(k/m) → yukarıdan aşağı geçişler arası süre periyottur
    float prev = body->position().x, t = 0.0f, firstCross = -1.0f, period = -1.0f;
    for (int i = 0; i < 2000 && period < 0.0f; ++i) {
        w.step(DT);
        t += DT;
        const float x = body->position().x;
        if (prev > 0.0f && x <= 0.0f) {
            if (firstCross < 0.0f) firstCross = t;
            else period = t - firstCross;
        }
        prev = x;
    }
    CHECK_NEAR(period, 2.0 * PI * std::sqrt(2.0 / 50.0), 0.02);   // 1.257 s
}

TEST(Forces, yay_newton_ucuncu_yasasi) {
    PhysicsWorld w;
    BodyDef a, b;
    a.collider = std::make_unique<CircleCollider>(0.1f);
    b.collider = std::make_unique<CircleCollider>(0.1f);
    a.mass = 1.0f;
    b.mass = 4.0f;
    b.position = {3.0f, 1.0f};
    RigidBody* pa = w.createBody(std::move(a));
    RigidBody* pb = w.createBody(std::move(b));
    w.addForce<SpringForceGenerator>(pa, pb, 30.0f, 1.0f);
    for (int i = 0; i < 240; ++i) w.step(DT);
    const Vector2D p = pa->velocity() * pa->mass() + pb->velocity() * pb->mass();
    CHECK(p == Vector2D{});                            // iç kuvvet toplam momentumu değiştirmez
    CHECK(pa->velocity() != Vector2D{});
}

TEST(Forces, surtunme_limit_hiz) {
    PhysicsWorld w;
    w.addForce<GravityGenerator>(Vector2D{0.0f, -9.81f});
    w.addForce<DragForceGenerator>(0.0f, 0.5f);        // yalnızca karesel terim
    BodyDef d;
    d.collider = std::make_unique<CircleCollider>(0.2f);
    d.mass = 1.0f;
    RigidBody* body = w.createBody(std::move(d));
    for (int i = 0; i < 120 * 10; ++i) w.step(DT);
    CHECK_NEAR(-body->velocity().y, std::sqrt(9.81 / 0.5), 1e-2);  // v_t = √(m·g / k2)
}

TEST(Forces, gecersiz_parametreler) {
    RigidBody a(std::make_unique<CircleCollider>(1.0f), 1.0f);
    RigidBody b(std::make_unique<CircleCollider>(1.0f), 1.0f);
    CHECK_THROWS(SpringForceGenerator(&a, &b, -1.0f, 1.0f), InvalidPhysicsParameterException);
    CHECK_THROWS(SpringForceGenerator(&a, &b, 1.0f, -1.0f), InvalidPhysicsParameterException);
    CHECK_THROWS(SpringForceGenerator(&a, &a, 1.0f, 1.0f), InvalidPhysicsParameterException);
    CHECK_THROWS(DragForceGenerator(-0.1f, 0.0f), InvalidPhysicsParameterException);
}

TEST(Forces, polimorfik_liste_ve_kaldirma) {
    PhysicsWorld w;
    ForceGenerator* g = w.addForce<GravityGenerator>();
    w.addForce<DragForceGenerator>(0.1f, 0.0f);
    CHECK(w.forces().size() == 2);
    CHECK(std::string(w.forces()[0]->name()) == "Gravity");
    w.removeForce(g);
    CHECK(w.forces().size() == 1);
    CHECK(std::string(w.forces()[0]->name()) == "Drag");
}

// ---------------------------------------------------------------- Dünya

TEST(PhysicsWorld, zıplayan_top_e_kare_yuksekligi) {
    PhysicsWorld w;
    w.addForce<GravityGenerator>(Vector2D{0.0f, -9.81f});
    addGround(w, 0.0f, 1.0f);
    BodyDef d;
    d.collider = std::make_unique<CircleCollider>(0.25f);
    d.material = Material(0.7f, 0.0f);
    d.position = {0.0f, 5.25f};                        // alt noktası 5 m yükseklikte
    RigidBody* ball = w.createBody(std::move(d));

    bool bounced = false;
    float apex = 0.0f;
    for (int i = 0; i < 120 * 4; ++i) {
        w.step(DT);
        if (ball->velocity().y > 0.0f) bounced = true;
        if (bounced) apex = std::fmax(apex, ball->position().y - 0.25f);
        if (bounced && ball->velocity().y < 0.0f) break;
    }
    CHECK(bounced);
    CHECK_NEAR(apex, 0.7 * 0.7 * 5.0, 0.15);           // h₁ = e²·h₀ = 2.45 m
}

TEST(PhysicsWorld, zeminde_duran_kutu_batmaz_donmez) {
    PhysicsWorld w;
    w.addForce<GravityGenerator>();
    addGround(w);
    RigidBody* box = addBox(w, {0.0f, 0.5f});
    for (int i = 0; i < 120 * 5; ++i) w.step(DT);
    CHECK_NEAR(box->position().y, 0.5, 0.03);
    CHECK_NEAR(box->angle(), 0.0, 1e-3);
    CHECK(box->velocity().length() < 0.05f);
}

TEST(PhysicsWorld, bes_kutuluk_yigin_ayakta_kalir) {
    PhysicsWorld w;
    w.addForce<GravityGenerator>();
    addGround(w);
    RigidBody* top = nullptr;
    for (int i = 0; i < 5; ++i) top = addBox(w, {0.0f, 0.5f + static_cast<float>(i) * 1.0f});
    for (int i = 0; i < 120 * 5; ++i) w.step(DT);
    CHECK_NEAR(top->position().x, 0.0, 0.1);
    CHECK_NEAR(top->position().y, 4.5, 0.15);
    CHECK_NEAR(top->angle(), 0.0, 0.05);
}

namespace {
float stackTopDrift(int boxes, bool warmStarting) {
    ImpulseSolver::Settings s;
    s.warmStarting = warmStarting;
    PhysicsWorld w(s);
    w.addForce<GravityGenerator>();
    addGround(w);
    RigidBody* top = nullptr;
    for (int i = 0; i < boxes; ++i) top = addBox(w, {0.0f, 0.5f + static_cast<float>(i)});
    for (int i = 0; i < 120 * 10; ++i) w.step(DT);
    return (top->position() - Vector2D{0.0f, 0.5f + static_cast<float>(boxes - 1)}).length();
}
} // namespace

TEST(PhysicsWorld, warm_starting_yuksek_yigini_ayakta_tutar) {
    CHECK(stackTopDrift(10, true) < 0.1f);             // 10 kutu, 10 saniye
    CHECK(stackTopDrift(10, false) > 1.0f);            // warm starting olmadan yıkılır
}

TEST(PhysicsWorld, kayan_kutu_surtunmeyle_durur) {
    PhysicsWorld w;
    w.addForce<GravityGenerator>(Vector2D{0.0f, -9.81f});
    addGround(w, 0.5f);
    RigidBody* box = addBox(w, {0.0f, 0.5f}, 1.0f, 0.5f);
    box->setVelocity({5.0f, 0.0f});
    for (int i = 0; i < 120 * 3; ++i) w.step(DT);
    CHECK(box->velocity().length() < 0.05f);
    CHECK_NEAR(box->position().x, 25.0 / (2.0 * 0.5 * 9.81), 0.3);   // d = v² / (2·μ·g) = 2.55 m
}

TEST(PhysicsWorld, buzda_kutu_daha_uzaga_kayar) {
    PhysicsWorld w;
    w.addForce<GravityGenerator>();
    addGround(w, 0.05f);
    RigidBody* box = addBox(w, {0.0f, 0.5f}, 1.0f, 0.05f);
    box->setVelocity({5.0f, 0.0f});
    for (int i = 0; i < 120 * 3; ++i) w.step(DT);
    CHECK(box->position().x > 10.0f);
}

namespace {
// Tam esnek top 4 saniye zıplar; toplam enerjideki yüzde değişim döner.
float elasticDriftPercent(float dt) {
    PhysicsWorld w;
    w.addForce<GravityGenerator>();
    addGround(w, 0.0f, 1.0f);
    BodyDef d;
    d.collider = std::make_unique<CircleCollider>(0.25f);
    d.material = Material(1.0f, 0.0f);
    d.position = {0.0f, 3.0f};
    w.createBody(std::move(d));
    w.step(dt);
    const float e0 = w.totalEnergy();
    for (int i = 0; i < static_cast<int>(4.0f / dt); ++i) w.step(dt);
    return (w.totalEnergy() - e0) / e0 * 100.0f;
}
} // namespace

TEST(PhysicsWorld, esnek_carpismada_enerji_dt_ile_korunuma_yakinsar) {
    // Yansıtılan hız o adımın yerçekimi artışını (g·dt) da içerdiğinden her sekmede
    // ~m·v·g·dt enerji eklenir: hata birinci mertebedir, dt yarıya inince yarıya iner.
    const float d120 = elasticDriftPercent(1.0f / 120.0f);
    const float d240 = elasticDriftPercent(1.0f / 240.0f);
    const float d480 = elasticDriftPercent(1.0f / 480.0f);
    CHECK(d240 < d120 * 0.6f);
    CHECK(d480 < d240 * 0.6f);
    CHECK(std::fabs(d480) < 2.5f);
}

TEST(PhysicsWorld, cisim_olusturma_ve_silme) {
    PhysicsWorld w;
    RigidBody* a = addBox(w, {0, 0});
    addBox(w, {5, 0});
    CHECK(w.bodyCount() == 2);
    w.destroyBody(a);
    CHECK(w.bodyCount() == 1);
    BodyDef empty;
    CHECK_THROWS(w.createBody(std::move(empty)), InvalidPhysicsParameterException);
}

TEST(PhysicsWorld, telemetri_sayaclari) {
    PhysicsWorld w;
    w.setBroadPhase(std::make_unique<BruteForceBroadPhase>());
    w.addForce<GravityGenerator>();
    addGround(w);
    for (int i = 0; i < 4; ++i) addBox(w, {static_cast<float>(i) * 3.0f, 0.45f});
    w.step(DT);
    const StepStats& s = w.lastStats();
    CHECK(s.bodies == 5);
    CHECK(s.broadPhaseTests == 10);                    // 5·4/2 çift
    CHECK(s.contacts == 4);
    CHECK(s.kineticEnergy >= 0.0f);
}
