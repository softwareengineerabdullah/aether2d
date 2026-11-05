// Aether2D — doğrulama deneyleri
// Simülasyon sonuçlarını analitik fizik formülleriyle karşılaştıran tablolar üretir.
// Kullanım: aether_deneyler [hafta6]

#include <cmath>
#include <cstdio>
#include <algorithm>
#include <chrono>
#include <cstring>
#include <fstream>
#include <map>
#include <memory>
#include <random>
#include <string>

#include "AllocCounter.hpp"
#include "common/SceneView.hpp"
#include "aether/collision/CollisionAlgorithms.hpp"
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
    view::writeSvg(path, w, quad.tree().bounds(), &quad.tree());
    std::printf("QuadTree SVG: %s  (%zu cisim, %d dugum, derinlik %d, %zu aday cift, %ld AABB testi; brute-force %zu)\n",
                path.c_str(), w.bodyCount(), quad.structureNodes(), quad.structureDepth(), pairs.size(),
                quad.lastTests(), w.bodyCount() * (w.bodyCount() - 1) / 2);
}

void hafta7() {
    quadTreeSvg("results/quadtree_sahne.svg");
}

// ---------------------------------------------------------------- Hafta 8

double msSince(std::chrono::steady_clock::time_point t0) {
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
}

// (1) Dar faz: köşeleri her testte std::vector'e kopyalayan eski yol ile yığındaki
//     VertexBuffer kullanan yeni yol.
void narrowPhaseAllocations() {
    PolygonCollider a = PolygonCollider::regular(6, 1.0f), b = PolygonCollider::regular(5, 1.0f);
    a.setTransform({{0.0f, 0.0f}, 0.1f});
    b.setTransform({{1.5f, 0.3f}, 0.4f});
    const int N = 1000000;
    int hits = 0;

    alloc_counter::Scope s1;
    auto t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < N; ++i) hits += algo::polygonVsPolygon(a.worldVertices(), b.worldVertices()).colliding;
    const double oldMs = msSince(t0);
    const std::size_t oldAllocs = s1.count();

    alloc_counter::Scope s2;
    t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < N; ++i) hits += a.checkCollision(b).colliding;
    const double newMs = msSince(t0);
    const std::size_t newAllocs = s2.count();

    std::printf("\n(1) Dar faz, 1.000.000 cokgen-cokgen testi (%d temas)\n", hits);
    std::printf("    yol                        ayirma      sure (ms)   test basina (ns)\n");
    std::printf("    vector kopyalari (eski)  %9zu   %10.1f   %10.1f\n", oldAllocs, oldMs, oldMs * 1e6 / N);
    std::printf("    VertexBuffer (yeni)      %9zu   %10.1f   %10.1f\n", newAllocs, newMs, newMs * 1e6 / N);
    std::printf("    hizlanma: %.2fx\n", oldMs / newMs);
}

// (2) Dünya adımı: karelere göre bellek ayırma sayısı. İlk karelerde vektörler
//     kapasitelerine ulaşana kadar büyür, sonra sıfıra iner.
void stepAllocations() {
    PhysicsWorld w;
    w.addForce<GravityGenerator>(Vector2D{0.0f, -G});
    BodyDef g;
    g.collider = std::make_unique<BoxCollider>(40.0f, 2.0f);
    g.mass = 0.0f;
    g.position = {0.0f, -1.0f};
    w.createBody(std::move(g));
    std::mt19937 rng(9u);
    std::uniform_real_distribution<float> x(-15.0f, 15.0f), y(1.0f, 20.0f), sz(0.3f, 0.7f);
    for (int i = 0; i < 300; ++i) {
        BodyDef d;
        if (i % 3 == 0) d.collider = std::make_unique<CircleCollider>(sz(rng));
        else if (i % 3 == 1) d.collider = std::make_unique<BoxCollider>(sz(rng) * 2, sz(rng) * 2);
        else d.collider = std::make_unique<PolygonCollider>(PolygonCollider::regular(6, sz(rng)));
        d.position = {x(rng), y(rng)};
        w.createBody(std::move(d));
    }
    std::printf("\n(2) 301 cisimlik yigin, 120 Hz: kare araliklarina gore bellek ayirma\n");
    std::printf("    kareler        ayirma   kare basina   temas (son)\n");
    const int ranges[][2] = {{1, 1}, {2, 10}, {11, 60}, {61, 240}, {241, 600}, {601, 1200}};
    int frame = 0;
    for (const auto& r : ranges) {
        alloc_counter::Scope s;
        for (; frame < r[1]; ++frame) w.step(DT);
        const int frames = r[1] - r[0] + 1;
        std::printf("    %4d-%-4d   %10zu   %11.2f   %11d\n", r[0], r[1], s.count(),
                    static_cast<double>(s.count()) / frames, w.lastStats().contacts);
    }
}

// (3) Cisim oluştur/sil: havuz ve tek tek new/delete
void poolVsHeap() {
    const int N = 200000;
    {
        PhysicsWorld w;
        w.reserveBodies(64);
        std::vector<RigidBody*> live;
        live.reserve(64);
        alloc_counter::Scope s;
        const auto t0 = std::chrono::steady_clock::now();
        for (int i = 0; i < N; ++i) {
            BodyDef d;
            d.collider = std::make_unique<CircleCollider>(0.5f);
            live.push_back(w.createBody(std::move(d)));
            if (live.size() == 64) {
                for (RigidBody* b : live) w.destroyBody(b);
                live.clear();
            }
        }
        const double ms = msSince(t0);
        std::printf("\n(3) %d cisim olustur/sil (64'erli dalgalar)\n", N);
        std::printf("    ObjectPool<RigidBody>: %.1f ms, %zu ayirma (yalniz collider), havuz blogu %zu, yeniden kullanim %zu\n",
                    ms, s.count(), w.poolStats().chunks, w.poolStats().reuses);
    }
    {
        std::vector<std::unique_ptr<RigidBody>> live;
        live.reserve(64);
        alloc_counter::Scope s;
        const auto t0 = std::chrono::steady_clock::now();
        for (int i = 0; i < N; ++i) {
            live.push_back(std::make_unique<RigidBody>(std::make_unique<CircleCollider>(0.5f), 1.0f));
            if (live.size() == 64) live.clear();
        }
        const double ms = msSince(t0);
        std::printf("    std::make_unique      : %.1f ms, %zu ayirma (cisim + collider)\n", ms, s.count());
    }
}

void hafta8() {
    std::printf("\n=== Hafta 8: bellek ===\n");
    narrowPhaseAllocations();
    stepAllocations();
    poolVsHeap();
}

// ---------------------------------------------------------------- Hafta 9

struct RunSummary {
    int frames{0};
    double meanMs{0}, maxMs{0};
    float e0{0}, e1{0};
    int maxContacts{0}, maxDepth{0};
};

RunSummary runScene(const std::string& file, PhysicsWorld& w, const SceneInfo& info, const std::string& csv) {
    TelemetryRecorder rec(csv);
    RunSummary r;
    const int frames = static_cast<int>(info.duration / info.dt + 0.5f);
    for (int f = 1; f <= frames; ++f) {
        const auto t0 = std::chrono::steady_clock::now();
        w.step(info.dt);
        const double ms = msSince(t0);
        rec.record(f, f * info.dt, w.lastStats(), ms);
        const StepStats& s = w.lastStats();
        if (f == 1) r.e0 = s.kineticEnergy + s.potentialEnergy;
        r.e1 = s.kineticEnergy + s.potentialEnergy;
        r.meanMs += ms;
        r.maxMs = std::fmax(r.maxMs, ms);
        r.maxContacts = std::max(r.maxContacts, s.contacts);
        r.maxDepth = std::max(r.maxDepth, s.treeDepth);
    }
    r.frames = frames;
    r.meanMs /= frames;
    (void)file;
    return r;
}

void hafta9() {
    std::printf("\n=== Hafta 9: sahne dosyalari ve telemetri ===\n");
    std::printf("\n(1) Sahneler (basliksiz calisma, telemetri results/telemetri_<sahne>.csv)\n");
    std::printf("    sahne         cisim   kare   ort. adim (ms)   en uzun (ms)   en cok temas   agac derinligi\n");
    for (const char* name : {"yigin", "sarkac", "rampa", "yagmur", "stres_2000"}) {
        const std::string file = std::string("scenes/") + name + ".txt";
        PhysicsWorld w;
        const SceneInfo info = SceneLoader::loadFile(file, w);
        const RunSummary r = runScene(file, w, info, std::string("results/telemetri_") + name + ".csv");
        std::printf("    %-12s %6zu  %5d   %14.3f   %12.3f   %12d   %14d\n", name, w.bodyCount(), r.frames, r.meanMs,
                    r.maxMs, r.maxContacts, r.maxDepth);
    }

    // (2) Tam adım: aynı sahne iki geniş faz ile. Sonuçlar birebir aynı olmalı.
    std::printf("\n(2) stres_2000: tam adim suresi, BruteForce ve QuadTree (ilk 3 s)\n");
    std::ofstream csv("results/benchmark_tam_adim.csv");
    csv << "time,brute_ms,quadtree_ms,brute_tests,quadtree_tests,contacts\n";
    PhysicsWorld a, b;
    SceneLoader::loadFile("scenes/stres_2000.txt", a);
    SceneLoader::loadFile("scenes/stres_2000.txt", b);
    a.setBroadPhase(std::make_unique<BruteForceBroadPhase>());
    double sumA = 0, sumB = 0;
    long testsA = 0, testsB = 0;
    bool identical = true;
    const int frames = 360;
    for (int f = 1; f <= frames; ++f) {
        auto t0 = std::chrono::steady_clock::now();
        a.step(DT);
        const double msA = msSince(t0);
        t0 = std::chrono::steady_clock::now();
        b.step(DT);
        const double msB = msSince(t0);
        sumA += msA;
        sumB += msB;
        testsA += a.lastStats().broadPhaseTests;
        testsB += b.lastStats().broadPhaseTests;
        if (f % 6 == 0)
            csv << f * DT << ',' << msA << ',' << msB << ',' << a.lastStats().broadPhaseTests << ','
                << b.lastStats().broadPhaseTests << ',' << b.lastStats().contacts << '\n';
    }
    for (std::size_t i = 0; i < a.bodyCount(); ++i)
        identical = identical && a.bodies()[i]->position().x == b.bodies()[i]->position().x &&
                    a.bodies()[i]->position().y == b.bodies()[i]->position().y;
    std::printf("    genis faz     ort. adim (ms)   kare basina AABB testi   kuramsal FPS\n");
    std::printf("    BruteForce    %14.3f   %22ld   %12.0f\n", sumA / frames, testsA / frames, 1000.0 / (sumA / frames));
    std::printf("    QuadTree      %14.3f   %22ld   %12.0f\n", sumB / frames, testsB / frames, 1000.0 / (sumB / frames));
    std::printf("    hizlanma %.2fx, son konumlar birebir ayni: %s\n", sumA / sumB, identical ? "evet" : "HAYIR");
}

// ---------------------------------------------------------------- Hafta 10

void rampValidation() {
    std::printf("\n(1) Egik duzlem (20 derece), scenes/rampa.txt: egim boyunca alinan yol\n");
    std::printf("    t (s)   buz sim   buz analitik   hata     disk sim   disk analitik   hata    celik   lastik\n");
    PhysicsWorld w;
    const SceneInfo info = SceneLoader::loadFile("scenes/rampa.txt", w);
    const float th = 20.0f * 3.14159265f / 180.0f;
    const float aIce = G * (std::sin(th) - std::sqrt(0.02f * 0.5f) * std::cos(th));
    const float aDisk = (2.0f / 3.0f) * G * std::sin(th);
    std::map<std::string, Vector2D> start;
    for (const auto& kv : info.named) start[kv.first] = kv.second->position();
    auto dist = [&](const char* n) { return (info.named.at(n)->position() - start[n]).length(); };
    for (int f = 1; f <= 150; ++f) {                   // buz 1.25 s civarında rampanın sonuna ulaşır
        w.step(info.dt);
        if (f % 30 != 0) continue;
        const float t = f * info.dt;
        const float ei = 0.5f * aIce * t * t, ed = 0.5f * aDisk * t * t;
        std::printf("    %5.2f   %7.3f   %12.3f   %+5.1f%%   %8.3f   %13.3f   %+5.1f%%   %5.3f   %6.3f\n", t, dist("buz"),
                    ei, 100.0f * (dist("buz") - ei) / ei, dist("top"), ed, 100.0f * (dist("top") - ed) / ed,
                    dist("celik"), dist("lastik"));
    }
}

void scaling() {
    // Kap genişliği ve yağmur yüksekliği √N ile büyür: her N'de yoğunluk aynı olur ve
    // cisimlerin hepsi 8 s içinde yere iner (en yüksek nokta ~1.3√N m).
    std::printf("\n(2) Olcekleme: kapta yagmur, 8 s (QuadTree, 8 iterasyon)\n");
    std::printf("        N   ort. adim (ms)   en uzun (ms)   60 FPS butcesi   son temas   kacan   NaN\n");
    std::ofstream csv("results/olcekleme.csv");
    csv << "N,mean_ms,max_ms,contacts,escaped,nan\n";
    for (int n : {500, 1000, 2000, 4000, 8000}) {
        const float root = std::sqrt(static_cast<float>(n));
        const float half = 1.2f * root;
        char scene[512];
        std::snprintf(scene, sizeof scene,
                      "world iterations=8\n"
                      "body shape=box w=%g h=2 pos=0,-1 static\n"
                      "body shape=box w=2 h=%g pos=%g,%g static\n"
                      "body shape=box w=2 h=%g pos=%g,%g static\n"
                      "rain count=%d area=%g,1,%g,%g size=0.3..0.5 seed=3\n",
                      2 * half + 4, 4 * half, -half - 1, 2 * half, 4 * half, half + 1, 2 * half, n, -half + 0.6f,
                      half - 0.6f, 1.0f + 1.3f * root);
        PhysicsWorld w;
        SceneLoader::loadString(scene, w);
        double sum = 0, mx = 0;
        const int frames = 960;
        for (int f = 0; f < frames; ++f) {
            const auto t0 = std::chrono::steady_clock::now();
            w.step(DT);
            const double ms = msSince(t0);
            sum += ms;
            mx = std::fmax(mx, ms);
        }
        int escaped = 0, nan = 0;
        for (const RigidBody* b : w.bodies()) {
            const Vector2D p = b->position();
            if (!std::isfinite(p.x) || !std::isfinite(p.y)) ++nan;
            else if (!b->isStatic() && (std::fabs(p.x) > half + 0.5f || p.y < -0.5f)) ++escaped;
        }
        const double mean = sum / frames;
        // 120 Hz fizikte 60 FPS'lik bir karede iki adım çalışır
        std::printf("    %5d   %14.3f   %12.3f   %13.0f%%   %9d   %5d   %3d\n", n, mean, mx, 100.0 * 2.0 * mean / 16.667,
                    w.lastStats().contacts, escaped, nan);
        csv << n << ',' << mean << ',' << mx << ',' << w.lastStats().contacts << ',' << escaped << ',' << nan << '\n';
    }
}

void hafta10() {
    std::printf("\n=== Hafta 10: final dogrulama ===\n");
    rampValidation();
    scaling();
}

} // namespace

int main(int argc, char** argv) {
    const std::string which = argc > 1 ? argv[1] : "hepsi";
    if (which == "hafta6" || which == "hepsi") hafta6();
    if (which == "hafta7" || which == "hepsi") hafta7();
    if (which == "hafta8" || which == "hepsi") hafta8();
    if (which == "hafta9" || which == "hepsi") hafta9();
    if (which == "hafta10" || which == "hepsi") hafta10();
    return 0;
}
