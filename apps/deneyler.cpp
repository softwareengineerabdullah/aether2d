// Aether2D — doğrulama deneyleri
// Simülasyon sonuçlarını analitik fizik formülleriyle karşılaştıran tablolar üretir.
// Kullanım: aether_deneyler [hafta6]

#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <memory>
#include <random>
#include <string>

#include "aether/Aether2D.hpp"

using namespace aether;

namespace {

constexpr float DT = 1.0f / 120.0f;
constexpr float G = 9.81f;

void addGround(PhysicsWorld& w, float mu, float e) {
    BodyDef g;
    g.collider = std::make_unique<BoxCollider>(200.0f, 2.0f);
    g.mass = 0.0f;
    g.material = Material(e, mu);
    g.position = {0.0f, -1.0f};
    w.createBody(std::move(g));
}

// ---------------------------------------------------------------- Hafta 6

void bounceTable() {
    std::printf("Deney 1: 5 m yukseklikten birakilan topun ilk sekme yuksekligi (h1 = e^2 * h0)\n\n");
    std::printf("   e     h1 analitik (m)   h1 simulasyon (m)   hata\n");
    std::printf("  ----   ---------------   -----------------   ------\n");
    for (float e : {0.2f, 0.4f, 0.6f, 0.8f, 0.9f}) {
        PhysicsWorld w;
        w.addForce<GravityGenerator>(Vector2D{0.0f, -G});
        addGround(w, 0.0f, 1.0f);
        BodyDef d;
        d.collider = std::make_unique<CircleCollider>(0.25f);
        d.material = Material(e, 0.0f);
        d.position = {0.0f, 5.25f};
        RigidBody* ball = w.createBody(std::move(d));
        bool up = false;
        float apex = 0.0f;
        for (int i = 0; i < 1200; ++i) {
            w.step(DT);
            if (ball->velocity().y > 0.0f) up = true;
            if (up) apex = std::fmax(apex, ball->position().y - 0.25f);
            if (up && ball->velocity().y < 0.0f) break;
        }
        const float exact = e * e * 5.0f;
        std::printf("  %.1f    %15.3f   %17.3f   %+5.1f%%\n", e, exact, apex, (apex - exact) / exact * 100.0f);
    }
}

void frictionTable() {
    std::printf("\nDeney 2: 5 m/s hizla kaydirilan kutunun durma mesafesi (d = v^2 / (2*mu*g))\n\n");
    std::printf("   mu    d analitik (m)   d simulasyon (m)   hata\n");
    std::printf("  ----   --------------   ----------------   ------\n");
    for (float mu : {0.2f, 0.3f, 0.5f, 0.7f, 1.0f}) {
        PhysicsWorld w;
        w.addForce<GravityGenerator>(Vector2D{0.0f, -G});
        addGround(w, mu, 0.0f);
        BodyDef d;
        d.collider = std::make_unique<BoxCollider>(1.0f, 1.0f);
        d.material = Material(0.0f, mu);
        d.position = {0.0f, 0.5f};
        d.velocity = {5.0f, 0.0f};
        RigidBody* box = w.createBody(std::move(d));
        for (int i = 0; i < 120 * 6; ++i) w.step(DT);
        const float exact = 25.0f / (2.0f * mu * G);
        const float sim = box->position().x;
        std::printf("  %.1f    %14.3f   %16.3f   %+5.1f%%\n", mu, exact, sim, (sim - exact) / exact * 100.0f);
    }
}

void springTable() {
    std::printf("\nDeney 3: Yay-kutle sisteminin periyodu (T = 2*pi*sqrt(m/k)), m = 1 kg\n\n");
    std::printf("    k (N/m)   T analitik (s)   T simulasyon (s)   hata\n");
    std::printf("  ---------   --------------   ----------------   ------\n");
    for (float k : {10.0f, 25.0f, 50.0f, 100.0f, 200.0f}) {
        PhysicsWorld w;
        BodyDef d;
        d.collider = std::make_unique<CircleCollider>(0.1f);
        d.mass = 1.0f;
        d.position = {1.0f, 0.0f};
        RigidBody* body = w.createBody(std::move(d));
        w.addForce<SpringForceGenerator>(body, Vector2D{}, k, 0.0f);
        float prev = 1.0f, t = 0.0f, first = -1.0f, period = -1.0f;
        for (int i = 0; i < 10000 && period < 0.0f; ++i) {
            w.step(DT);
            t += DT;
            const float x = body->position().x;
            if (prev > 0.0f && x <= 0.0f) {
                if (first < 0.0f) first = t;
                else period = t - first;
            }
            prev = x;
        }
        const float exact = 2.0f * 3.14159265f * std::sqrt(1.0f / k);
        std::printf("  %9.0f   %14.4f   %16.4f   %+5.1f%%\n", k, exact, period, (period - exact) / exact * 100.0f);
    }
}

void dragTable() {
    std::printf("\nDeney 4: Karesel surtunmeyle dusen cismin limit hizi (v_t = sqrt(m*g/k2)), m = 1 kg\n\n");
    std::printf("    k2     v_t analitik (m/s)   v_t simulasyon (m/s)   hata\n");
    std::printf("  -----   ------------------   --------------------   ------\n");
    for (float k2 : {0.05f, 0.1f, 0.25f, 0.5f, 1.0f}) {
        PhysicsWorld w;
        w.addForce<GravityGenerator>(Vector2D{0.0f, -G});
        w.addForce<DragForceGenerator>(0.0f, k2);
        BodyDef d;
        d.collider = std::make_unique<CircleCollider>(0.2f);
        RigidBody* body = w.createBody(std::move(d));
        for (int i = 0; i < 120 * 30; ++i) w.step(DT);
        const float exact = std::sqrt(G / k2);
        const float sim = -body->velocity().y;
        std::printf("  %5.2f   %18.3f   %20.3f   %+5.2f%%\n", k2, exact, sim, (sim - exact) / exact * 100.0f);
    }
}

void stackTable() {
    std::printf("\nDeney 5: Kutu yigini, 10 s sonra en ustteki kutunun konumu (warm starting acik / kapali)\n\n");
    std::printf("                    warm starting ACIK                 warm starting KAPALI\n");
    std::printf("   kutu    yatay (m)  dikey (m)  aci (der)     yatay (m)  dikey (m)  aci (der)\n");
    std::printf("  -----    ---------  ---------  ---------     ---------  ---------  ---------\n");
    for (int n : {2, 5, 10, 15, 20}) {
        std::printf("  %5d", n);
        for (bool warm : {true, false}) {
            ImpulseSolver::Settings s;
            s.warmStarting = warm;
            PhysicsWorld w(s);
            w.addForce<GravityGenerator>(Vector2D{0.0f, -G});
            addGround(w, 0.5f, 0.0f);
            RigidBody* top = nullptr;
            for (int i = 0; i < n; ++i) {
                BodyDef d;
                d.collider = std::make_unique<BoxCollider>(1.0f, 1.0f);
                d.material = Material(0.0f, 0.5f);
                d.position = {0.0f, 0.5f + static_cast<float>(i)};
                top = w.createBody(std::move(d));
            }
            for (int i = 0; i < 120 * 10; ++i) w.step(DT);
            std::printf("    %9.3f  %9.3f  %9.2f ", top->position().x,
                        top->position().y - (0.5f + static_cast<float>(n - 1)), top->angle() * 57.2958f);
        }
        std::printf("\n");
    }
}

void energyTable() {
    std::printf("\nDeney 6: Tam esnek (e = 1) topun 4 s sonundaki toplam enerji degisimi\n\n");
    std::printf("     dt       enerji degisimi\n");
    std::printf("  -------     ---------------\n");
    for (int hz : {60, 120, 240, 480, 960}) {
        const float dt = 1.0f / static_cast<float>(hz);
        PhysicsWorld w;
        w.addForce<GravityGenerator>(Vector2D{0.0f, -G});
        addGround(w, 0.0f, 1.0f);
        BodyDef d;
        d.collider = std::make_unique<CircleCollider>(0.25f);
        d.material = Material(1.0f, 0.0f);
        d.position = {0.0f, 3.0f};
        w.createBody(std::move(d));
        w.step(dt);
        const float e0 = w.totalEnergy();
        for (int i = 0; i < static_cast<int>(4.0f / dt); ++i) w.step(dt);
        std::printf("  1/%-5d     %+14.2f%%\n", hz, (w.totalEnergy() - e0) / e0 * 100.0f);
    }
}

void hafta6() {
    bounceTable();
    frictionTable();
    springTable();
    dragTable();
    stackTable();
    energyTable();
}

// ---------------------------------------------------------------- Hafta 7

// Bir yığın sahnesi kurar, 6 s simüle eder ve QuadTree hücrelerini cisimlerle
// birlikte SVG olarak çizer.
void quadTreeSvg(const std::string& path) {
    PhysicsWorld w;
    w.addForce<GravityGenerator>(Vector2D{0.0f, -G});
    BodyDef g;
    g.collider = std::make_unique<BoxCollider>(80.0f, 2.0f);
    g.mass = 0.0f;
    g.position = {40.0f, 1.0f};
    w.createBody(std::move(g));
    std::mt19937 rng(7u);
    std::uniform_real_distribution<float> x(25.0f, 55.0f), y(4.0f, 70.0f), s(0.35f, 0.7f);
    for (int i = 0; i < 500; ++i) {
        BodyDef d;
        if (i % 3 == 0) d.collider = std::make_unique<CircleCollider>(s(rng));
        else if (i % 3 == 1) d.collider = std::make_unique<BoxCollider>(s(rng) * 2, s(rng) * 2);
        else d.collider = std::make_unique<PolygonCollider>(PolygonCollider::regular(5, s(rng)));
        d.position = {x(rng), y(rng)};
        w.createBody(std::move(d));
    }
    for (int i = 0; i < 120 * 6; ++i) w.step(DT);

    QuadTreeBroadPhase quad;
    std::vector<BodyPair> pairs;
    quad.computePairs(w.bodies(), pairs);
    const AABB root = quad.tree().bounds();
    const float sc = 10.0f, W = (root.max.x - root.min.x) * sc, H = (root.max.y - root.min.y) * sc;
    auto X = [&](float v) { return (v - root.min.x) * sc; };
    auto Y = [&](float v) { return H - (v - root.min.y) * sc; };

    std::ofstream svg(path);
    svg << "<svg xmlns='http://www.w3.org/2000/svg' viewBox='-2 -2 " << W + 4 << ' ' << H + 4
        << "' font-family='Arial'>\n<rect x='0' y='0' width='" << W << "' height='" << H << "' fill='#F8FAFC'/>\n";
    quad.tree().forEachNode([&](const AABB& b, int, bool leaf) {
        if (!leaf) return;
        svg << "<rect x='" << X(b.min.x) << "' y='" << Y(b.max.y) << "' width='" << (b.max.x - b.min.x) * sc
            << "' height='" << (b.max.y - b.min.y) * sc << "' fill='none' stroke='#94A3B8' stroke-width='0.8'/>\n";
    });
    std::vector<Vector2D> outline;
    for (const RigidBody* b : w.bodies()) {
        const Collider& c = *b->collider();
        c.worldOutline(outline);                       // polimorfik: tür sorgusu yok
        const char* fill = b->isStatic() ? "#475569"
                           : c.type() == ShapeType::Circle ? "#2563EB"
                           : c.type() == ShapeType::Box    ? "#0891B2"
                                                           : "#7C3AED";
        svg << "<polygon points='";
        for (const Vector2D& p : outline) svg << X(p.x) << ',' << Y(p.y) << ' ';
        svg << "' fill='" << fill << "' fill-opacity='0.8'/>\n";
    }
    svg << "</svg>\n";
    std::printf("QuadTree SVG: %s  (%zu cisim, %d dugum, derinlik %d, %zu aday cift, %ld AABB testi; brute-force %zu)\n",
                path.c_str(), w.bodyCount(), quad.structureNodes(), quad.structureDepth(), pairs.size(),
                quad.lastTests(), w.bodyCount() * (w.bodyCount() - 1) / 2);
}

void hafta7() {
    quadTreeSvg("results/quadtree_sahne.svg");
}

} // namespace

int main(int argc, char** argv) {
    const std::string which = argc > 1 ? argv[1] : "hepsi";
    if (which == "hafta6" || which == "hepsi") hafta6();
    if (which == "hafta7" || which == "hepsi") hafta7();
    return 0;
}
