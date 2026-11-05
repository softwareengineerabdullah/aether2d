#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>

#include "TestFramework.hpp"
#include "aether/Aether2D.hpp"

using namespace aether;

namespace {

// Hatanın hangi satırda ve hangi mesajla raporlandığını döndürür
std::pair<int, std::string> parseError(const std::string& text) {
    PhysicsWorld w;
    try {
        SceneLoader::loadString(text, w);
    } catch (const SceneParseException& e) {
        return {e.line(), e.detail()};
    }
    return {-1, ""};
}

bool contains(const std::string& s, const std::string& part) {
    return s.find(part) != std::string::npos;
}

} // namespace

TEST(SceneLoader, temel_sahne) {
    PhysicsWorld w;
    const SceneInfo info = SceneLoader::loadString(R"(
        # yorum satiri
        scene name=deneme
        sim dt=1/60 duration=3
        world gravity=0,-5 iterations=7 broadphase=brute warmstart=off
        body shape=box w=10 h=1 pos=0,-0.5 static        # zemin
        body shape=circle r=0.5 pos=1,4 vel=2,0 material=rubber name=top
        body shape=polygon sides=6 r=0.4 pos=-1,3 angle=90 mass=2
        body shape=polygon vertices=0,0;1,0;0,1 pos=3,3 restitution=0.5 friction=0.1
    )", w);
    CHECK(info.name == "deneme");
    CHECK_NEAR(info.dt, 1.0f / 60.0f, 1e-7f);
    CHECK_NEAR(info.duration, 3.0f, 1e-6f);
    CHECK(info.bodiesCreated == 4 && w.bodyCount() == 4);
    CHECK(w.bodies()[0]->isStatic());
    CHECK(std::string(w.broadPhase().name()) == "BruteForce");
    CHECK(w.solver().settings().iterations == 7);
    CHECK(!w.solver().settings().warmStarting);
    const RigidBody* top = info.named.at("top");
    CHECK(top->velocity() == Vector2D(2.0f, 0.0f));
    CHECK_NEAR(top->material().restitution(), 0.8f, 1e-6f);
    CHECK_NEAR(w.bodies()[2]->angle(), 1.5707963f, 1e-5f);   // derece → radyan
    CHECK_NEAR(w.bodies()[2]->mass(), 2.0f, 1e-6f);
    CHECK_NEAR(w.bodies()[3]->material().friction(), 0.1f, 1e-6f);
    CHECK(info.forcesCreated == 1);                    // yerçekimi
}

TEST(SceneLoader, yay_ve_varsayilan_dinlenme_boyu) {
    PhysicsWorld w;
    const SceneInfo info = SceneLoader::loadString(
        "world gravity=0,0\n"
        "body shape=circle r=0.2 pos=0,0 name=a\n"
        "body shape=circle r=0.2 pos=3,4 name=b\n"
        "body shape=circle r=0.2 pos=20,0 name=c\n"
        "spring a=a b=b k=10\n"                         // rest verilmedi: başlangıç uzaklığı (5)
        "spring a=c anchor=20,10 k=5 rest=2 damping=0.1\n", w);
    CHECK(info.forcesCreated == 2);
    // İlk yay dinlenme boyunda (5) kurulduysa kuvvet üretmez: 1 s sonra 'a' yerinde;
    // ikinci yay (rest=2, uzunluk 10) 'c'yi çapaya doğru çekmiş olmalı
    for (int i = 0; i < 120; ++i) w.step(1.0f / 120.0f);
    CHECK((info.named.at("a")->position() - Vector2D(0.0f, 0.0f)).length() < 1e-4f);
    CHECK(info.named.at("c")->position().y > 1.0f);
}

TEST(SceneLoader, yagmur_belirlenimci) {
    const char* text = "rain count=150 area=-5,0,5,20 size=0.2..0.4 seed=11 shapes=circle,polygon\n";
    PhysicsWorld a, b;
    SceneLoader::loadString(text, a);
    SceneLoader::loadString(text, b);
    CHECK(a.bodyCount() == 150);
    bool same = true;
    for (std::size_t i = 0; i < a.bodyCount(); ++i)
        same = same && a.bodies()[i]->position() == b.bodies()[i]->position() &&
               a.bodies()[i]->collider()->type() == b.bodies()[i]->collider()->type();
    CHECK(same);
    CHECK(a.bodies()[0]->collider()->type() == ShapeType::Circle);
    CHECK(a.bodies()[1]->collider()->type() == ShapeType::Polygon);
}

TEST(SceneLoader, hatalar_satir_numarasiyla_raporlanir) {
    auto e = parseError("scene name=x\n\nbody shape=circle raduis=1\n");
    CHECK(e.first == 3);                               // boş satır da sayılır
    CHECK(contains(e.second, "eksik anahtar: r"));

    e = parseError("body shape=circle r=1 raduis=1\n");
    CHECK(e.first == 1 && contains(e.second, "bilinmeyen anahtar: raduis"));

    e = parseError("# yorum\nbodyy shape=box w=1 h=1\n");
    CHECK(e.first == 2 && contains(e.second, "bilinmeyen komut: bodyy"));

    e = parseError("body shape=circle r=abc\n");
    CHECK(contains(e.second, "sayi bekleniyordu"));

    e = parseError("body shape=hexagon r=1\n");
    CHECK(contains(e.second, "bilinmeyen sekil"));

    e = parseError("body shape=circle r=1 r=2\n");
    CHECK(contains(e.second, "iki kez"));

    e = parseError("spring a=yok anchor=0,0 k=1\n");
    CHECK(contains(e.second, "adinda cisim yok"));

    e = parseError("world\nworld\n");
    CHECK(e.first == 2);

    e = parseError("sim dt=1/0\n");
    CHECK(contains(e.second, "sifira bolme"));

    e = parseError("body shape=circle r=1 statik\n");
    CHECK(contains(e.second, "bilinmeyen bayrak: statik"));
}

TEST(SceneLoader, fizik_dogrulama_hatasi_satira_sarilir) {
    // Negatif yarıçap CircleCollider yapıcısında yakalanır; yükleyici satırı ekler
    const auto e = parseError("scene name=x\nbody shape=circle r=-1\n");
    CHECK(e.first == 2);
    CHECK(contains(e.second, "radius"));
    const auto e2 = parseError("body shape=box w=1 h=1 restitution=1.5\n");
    CHECK(e2.first == 1);
    const auto e3 = parseError("body shape=polygon vertices=0,0;1,1;2,2\n");   // doğrusal: alan 0
    CHECK(e3.first == 1);
}

TEST(SceneLoader, dosya_bulunamadi) {
    PhysicsWorld w;
    try {
        SceneLoader::loadFile("olmayan/dosya.txt", w);
        CHECK(false);
    } catch (const SceneParseException& e) {
        CHECK(e.line() == 0);
        CHECK(contains(e.what(), "olmayan/dosya.txt"));
    }
    // std::runtime_error olarak da yakalanabilir
    CHECK_THROWS(SceneLoader::loadFile("olmayan.txt", w), std::runtime_error);
}

TEST(SceneLoader, depodaki_sahneler_yuklenir) {
    const char* files[] = {"scenes/yigin.txt", "scenes/sarkac.txt", "scenes/rampa.txt", "scenes/yagmur.txt",
                           "scenes/stres_2000.txt"};
    const int expected[] = {121, 12, 9, 1005, 2003};
    for (int i = 0; i < 5; ++i) {
        PhysicsWorld w;
        const SceneInfo info = SceneLoader::loadFile(files[i], w);
        CHECK(info.bodiesCreated == expected[i]);
    }
}

TEST(SceneLoader, piramit_ayakta_kalir_iterasyon_artinca_bozulmaz) {
    // Regresyon (9. hafta): sekme hedefi warm-start itmeleri uygulandıktan sonra
    // ölçülüyordu; 15 katlı ahşap (e=0.3) piramit 20 iterasyonda dağılıyordu.
    // Doğru çözücüde iterasyon artınca sonuç kötüleşmemelidir.
    for (int iterations : {10, 20, 40}) {
        PhysicsWorld w;
        const SceneInfo info = SceneLoader::loadFile("scenes/yigin.txt", w);
        ImpulseSolver::Settings s = w.solver().settings();
        s.iterations = iterations;
        w.solver().setSettings(s);
        const Vector2D topStart = w.bodies().back()->position();
        for (int i = 0; i < 480; ++i) w.step(info.dt);
        const Vector2D topEnd = w.bodies().back()->position();
        float maxAngle = 0.0f;
        for (const RigidBody* b : w.bodies()) maxAngle = std::fmax(maxAngle, std::fabs(b->angle()));
        CHECK(std::fabs(topEnd.x - topStart.x) < 0.02f);
        CHECK(std::fabs(topEnd.y - topStart.y) < 0.1f);   // yalnızca slop kadar çökme
        CHECK(maxAngle < 0.01f);                       // < 0.6°
    }
}

TEST(Telemetri, csv_basligi_ve_satirlar) {
    const std::string path = "build/test_telemetri.csv";
    {
        PhysicsWorld w;
        SceneLoader::loadString("world\nbody shape=box w=10 h=1 static\nbody shape=circle r=0.5 pos=0,3\n", w);
        TelemetryRecorder rec(path);
        for (int f = 1; f <= 30; ++f) {
            w.step(1.0f / 60.0f);
            rec.record(f, f / 60.0f, w.lastStats(), 0.5);
        }
        CHECK(rec.rows() == 30);
    }                                                  // yıkıcı dosyayı kapatır
    std::ifstream in(path);
    std::string line;
    std::getline(in, line);
    CHECK(line == TelemetryRecorder::header());
    int rows = 0;
    std::string last;
    while (std::getline(in, line)) {
        ++rows;
        last = line;
    }
    CHECK(rows == 30);
    CHECK(last.rfind("30,", 0) == 0);
    CHECK(contains(last, ",2000"));                    // step_ms 0.5 → fps 2000
    std::remove(path.c_str());
}

TEST(Telemetri, acilamayan_dosya) {
    CHECK_THROWS(TelemetryRecorder("olmayan_klasor/x.csv"), std::runtime_error);
}

TEST(Final, rampada_buz_kayar_disk_yuvarlanir_analitik) {
    // Eğik düzlem (20°): buz kutu a = g(sinθ − μcosθ), μ = sqrt(0.02·0.5);
    // dolu disk kaymadan yuvarlanır: a = g·sinθ / (1 + I/(m r²)) = (2/3)·g·sinθ
    PhysicsWorld w;
    const SceneInfo info = SceneLoader::loadFile("scenes/rampa.txt", w);
    const float th = 20.0f * 3.14159265f / 180.0f, g = 9.81f, t = 1.0f;
    const Vector2D ice0 = info.named.at("buz")->position(), disk0 = info.named.at("top")->position();
    const Vector2D steel0 = info.named.at("celik")->position();
    for (int i = 0; i < 120; ++i) w.step(info.dt);
    const float sIce = (info.named.at("buz")->position() - ice0).length();
    const float sDisk = (info.named.at("top")->position() - disk0).length();
    const float expIce = 0.5f * g * (std::sin(th) - std::sqrt(0.01f) * std::cos(th)) * t * t;
    const float expDisk = 0.5f * (2.0f / 3.0f) * g * std::sin(th) * t * t;
    CHECK(std::fabs(sIce - expIce) / expIce < 0.05f);
    CHECK(std::fabs(sDisk - expDisk) / expDisk < 0.05f);
    CHECK((info.named.at("celik")->position() - steel0).length() < 0.02f);   // μ=0.45 > tan20°: durur
}

TEST(Final, bin_cisim_dayaniklilik) {
    // 1005 cisimlik yağmur: 6 s boyunca NaN yok, kaptan kaçan yok, enerji patlamıyor
    PhysicsWorld w;
    const SceneInfo info = SceneLoader::loadFile("scenes/yagmur.txt", w);
    CHECK(w.bodyCount() >= 1000);
    w.step(info.dt);                                   // telemetri ilk adımdan sonra dolar
    const float e0 = w.totalEnergy();
    CHECK(e0 > 0.0f);
    float maxEnergy = 0.0f;
    for (int i = 1; i < 720; ++i) {
        w.step(info.dt);
        maxEnergy = std::fmax(maxEnergy, w.totalEnergy());
    }
    int bad = 0, escaped = 0;
    for (const RigidBody* b : w.bodies()) {
        const Vector2D p = b->position();
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(b->angle())) ++bad;
        if (!b->isStatic() && (p.x < -25.5f || p.x > 25.5f || p.y < -0.5f)) ++escaped;
    }
    CHECK(bad == 0);
    CHECK(escaped == 0);
    CHECK(maxEnergy <= e0 * 1.001f);                   // sönümlü sistem: toplam enerji artmamalı
    CHECK(w.totalEnergy() < e0 * 0.5f);                // düşüşte enerjinin çoğu çarpışmalarda harcanır
    CHECK(w.lastStats().contacts > 1000);
}
