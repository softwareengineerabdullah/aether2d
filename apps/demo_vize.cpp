// Aether2D — Vize prototipi
//
// Dört bölümden oluşur:
//   1) Matematik kütüphanesi ve operatör aşırı yükleme
//   2) RigidBody + Semi-Implicit Euler: serbest düşmenin analitik çözümle karşılaştırılması
//   3) Double Dispatch: 3 şekil × 3 şekil çarpışma matrisi (yalnızca Collider& üzerinden)
//   4) Canlı simülasyon: terminalde hareket eden cisimler, çarpışanlar kırmızı
//
// Kullanım: aether_demo [--auto] [--frames N] [--no-color]
//   --auto      bölümler arasında Enter beklemeden çalışır
//   --frames N  canlı simülasyonun kare sayısı (varsayılan 400, 0 = atla)

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "aether/Aether2D.hpp"

using namespace aether;

namespace {

constexpr float PI = 3.14159265358979f;

struct Options {
    bool autoMode = false;
    bool color = true;
    int frames = 400;
};

Options g_opt;

const char* red() { return g_opt.color ? "\x1b[1;31m" : ""; }
const char* dim() { return g_opt.color ? "\x1b[2m" : ""; }
const char* bold() { return g_opt.color ? "\x1b[1m" : ""; }
const char* cyan() { return g_opt.color ? "\x1b[36m" : ""; }
const char* reset() { return g_opt.color ? "\x1b[0m" : ""; }

void header(const std::string& title) {
    std::cout << '\n' << bold() << "=== " << title << " ===" << reset() << "\n\n";
}

void pause() {
    if (g_opt.autoMode) return;
    std::cout << dim() << "\n[devam etmek icin Enter]" << reset() << std::flush;
    std::string line;
    std::getline(std::cin, line);
}

// ---------------------------------------------------------------- 1
void mathSection() {
    header("1. Matematik kutuphanesi ve operator asiri yukleme");
    const Vector2D a{3.0f, 4.0f};
    const Vector2D b{1.0f, -2.0f};
    std::cout << "a = " << a << ",  b = " << b << '\n'
              << "a + b        = " << (a + b) << '\n'
              << "a - b        = " << (a - b) << '\n'
              << "2 * a        = " << (2.0f * a) << "   (uye olmayan operator*)\n"
              << "-b           = " << (-b) << '\n'
              << "a.dot(b)     = " << a.dot(b) << '\n'
              << "a.cross(b)   = " << a.cross(b) << '\n'
              << "|a|          = " << a.length() << '\n'
              << "a.normalized = " << a.normalized() << '\n'
              << "0.1+0.2 == 0.3 ? " << std::boolalpha
              << (Vector2D(0.1f + 0.2f, 0) == Vector2D(0.3f, 0)) << "  (1e-6 toleransli ==)\n\n";

    const Matrix2x2 r = Matrix2x2::rotation(PI / 2.0f);
    std::cout << "R(90 derece)        = " << r << '\n'
              << "R * (1, 0)          = " << (r * Vector2D(1, 0)) << '\n'
              << "R * R^T             = " << (r * r.transpose()) << "  (birim matris)\n";

    const Transform t{{10.0f, 5.0f}, PI / 2.0f};
    std::cout << "Transform{(10,5), 90}.toWorld((1,0)) = " << t.toWorld({1, 0}) << '\n'
              << "                     .toLocal(...)    = " << t.toLocal(t.toWorld({1, 0})) << '\n';
}

// ---------------------------------------------------------------- 2
void freeFallSection() {
    header("2. RigidBody + Semi-Implicit Euler: serbest dusme dogrulamasi");
    const float g = -9.81f;
    const float dt = 1.0f / 60.0f;
    RigidBody ball(std::make_unique<CircleCollider>(0.5f), 2.0f, Material::rubber());
    ball.setPosition({0.0f, 50.0f});

    std::cout << "Kutle " << ball.mass() << " kg, I = " << ball.inertia() << " kg*m^2, dt = 1/60 s, y0 = 50 m\n\n";
    std::cout << std::fixed << std::setprecision(4);
    std::cout << "   t (s)   y_sim (m)   y_analitik (m)   hata (m)    v_sim (m/s)\n";
    std::cout << "  ------  ----------  ---------------  ---------   -----------\n";

    int step = 0;
    for (int second = 0; second <= 3; ++second) {
        while (step < second * 60) {
            ball.applyForce({0.0f, g * ball.mass()});
            ball.integrate(dt);
            ++step;
        }
        const float t = static_cast<float>(step) * dt;
        const float exact = 50.0f + 0.5f * g * t * t;
        std::cout << "  " << std::setw(6) << t << "  " << std::setw(10) << ball.position().y << "  " << std::setw(15)
                  << exact << "  " << std::setw(9) << (ball.position().y - exact) << "   " << std::setw(11)
                  << ball.velocity().y << '\n';
    }
    std::cout << std::defaultfloat;
    std::cout << "\nHata dt ile orantili (birinci mertebe yontem); hiz analitik cozumle birebir ortusur.\n";

    std::cout << "\nKapsulleme / istisna testi:\n";
    try {
        ball.setMass(-3.0f);
    } catch (const InvalidPhysicsParameterException& e) {
        std::cout << "  setMass(-3)          -> " << red() << e.what() << reset() << '\n';
    }
    try {
        Material bad(1.7f, 0.2f);
    } catch (const std::invalid_argument& e) {           // standart istisna olarak da yakalanır
        std::cout << "  Material(1.7, 0.2)   -> " << red() << e.what() << reset() << '\n';
    }
    std::cout << "  Cismin kutlesi degismedi: " << ball.mass() << " kg\n";
}

// ---------------------------------------------------------------- 3
void dispatchSection() {
    header("3. Double Dispatch: dynamic_cast olmadan 3x3 sekil cifti");

    std::vector<std::unique_ptr<Collider>> shapes;
    shapes.push_back(std::make_unique<CircleCollider>(1.0f));
    shapes.push_back(std::make_unique<BoxCollider>(2.0f, 1.5f));
    shapes.push_back(std::make_unique<PolygonCollider>(PolygonCollider::regular(5, 1.0f)));

    std::cout << "Her cift yalnizca 'const Collider&' uzerinden cagrilir: a.checkCollision(b)\n"
              << "A konumu (0,0) aci 0.2 rad, B konumu (1.2, 0.4) aci -0.3 rad\n\n";
    std::cout << "  A         B           carpisma  normal (A->B)          derinlik\n";
    std::cout << "  --------  ----------  --------  ---------------------  --------\n";

    for (const auto& protoA : shapes) {
        for (const auto& protoB : shapes) {
            std::unique_ptr<Collider> a = protoA->clone();
            std::unique_ptr<Collider> b = protoB->clone();
            a->setTransform({{0.0f, 0.0f}, 0.2f});
            b->setTransform({{1.2f, 0.4f}, -0.3f});
            const Collider& ra = *a;                  // statik tür: Collider
            const Collider& rb = *b;
            const CollisionManifold m = ra.checkCollision(rb);

            std::ostringstream n;
            n << std::fixed << std::setprecision(3) << m.normal;
            std::cout << "  " << std::left << std::setw(8) << ra.name() << "  " << std::setw(10) << rb.name() << "  "
                      << std::setw(8) << (m.colliding ? "EVET" : "hayir") << "  " << std::setw(21) << n.str() << "  "
                      << std::fixed << std::setprecision(3) << m.penetration << std::defaultfloat << std::right
                      << '\n';
        }
    }

    std::cout << "\nCagri zinciri (ornek Circle x Box):\n"
              << "  circle.checkCollision(box)            // 1. gonderim: circle'in turu cozulur\n"
              << "    -> box.checkCollisionWith(*this)    // 2. gonderim: box'in turu cozulur,\n"
              << "                                        //    asiri yukleme CircleCollider& secilir\n"
              << "      -> algo::polygonVsCircle(...)     // dogru geometrik algoritma\n";
}

// ---------------------------------------------------------------- 4
struct Canvas {
    int cols = 76;
    int rows = 22;
    float worldW = 38.0f;                              // 1 birim = 2 sutun (karakterler ~2:1 uzun)
    float worldH = 22.0f;
};

void liveSection() {
    if (g_opt.frames <= 0) return;
    header("4. Canli prototip: hareket + carpisma tespiti");
    std::cout << "Cisimler sabit hizla ilerler ve doner; carpisan cisimler " << red() << "kirmizi" << reset()
              << " cizilir.\n"
              << "Bu asamada carpisma TEPKISI yoktur (Impulse Solver 6. hafta); cisimler birbirinin icinden gecer.\n"
              << "Sahne sinirlarinda hiz yansitilir (yalnizca demo icin).\n";
    pause();

    const Canvas cv;
    struct Actor {
        RigidBody body;
        char glyph;
    };
    std::vector<Actor> actors;
    auto add = [&](std::unique_ptr<Collider> c, Vector2D p, Vector2D v, float w, char glyph) {
        RigidBody b(std::move(c), 1.0f);
        b.setPosition(p);
        b.setVelocity(v);
        b.setAngularVelocity(w);
        actors.push_back({std::move(b), glyph});
    };
    add(std::make_unique<CircleCollider>(2.0f), {6, 15}, {5.5f, -2.0f}, 0.0f, 'o');
    add(std::make_unique<CircleCollider>(1.4f), {30, 6}, {-4.0f, 3.0f}, 0.0f, 'o');
    add(std::make_unique<BoxCollider>(6.0f, 3.0f), {19, 11}, {1.5f, 2.5f}, 0.9f, '#');
    add(std::make_unique<BoxCollider>(3.0f, 3.0f), {8, 5}, {3.0f, 1.0f}, -1.4f, '#');
    add(std::make_unique<PolygonCollider>(PolygonCollider::regular(5, 2.4f)), {31, 16}, {-3.0f, -2.5f}, 0.6f, '*');
    add(std::make_unique<PolygonCollider>(std::vector<Vector2D>{{-2, -1.5f}, {2.5f, -1.5f}, {0, 2}}), {14, 18},
        {-2.0f, -3.5f}, -0.8f, '^');

    const float dt = 1.0f / 30.0f;
    std::cout << "\x1b[2J";
    int totalHits = 0;
    long aabbTests = 0, narrowTests = 0;

    for (int frame = 0; frame < g_opt.frames; ++frame) {
        // Hareket
        for (Actor& a : actors) {
            a.body.integrate(dt);
            const AABB box = a.body.collider()->computeAABB();
            Vector2D v = a.body.velocity();
            Vector2D p = a.body.position();
            if ((box.min.x < 0 && v.x < 0) || (box.max.x > cv.worldW && v.x > 0)) v.x = -v.x;
            if ((box.min.y < 0 && v.y < 0) || (box.max.y > cv.worldH && v.y > 0)) v.y = -v.y;
            a.body.setVelocity(v);
            a.body.setPosition(p);
        }

        // Çarpışma: AABB ön elemesi + Double Dispatch dar faz (O(N²); QuadTree 7. hafta)
        std::vector<bool> hit(actors.size(), false);
        std::vector<std::string> log;
        for (std::size_t i = 0; i < actors.size(); ++i) {
            for (std::size_t j = i + 1; j < actors.size(); ++j) {
                const Collider& a = *actors[i].body.collider();
                const Collider& b = *actors[j].body.collider();
                ++aabbTests;
                if (!a.computeAABB().overlaps(b.computeAABB())) continue;
                ++narrowTests;
                const CollisionManifold m = a.checkCollision(b);
                if (!m.colliding) continue;
                hit[i] = hit[j] = true;
                ++totalHits;
                std::ostringstream os;
                os << std::fixed << std::setprecision(2) << "  " << a.name() << '#' << i << " x " << b.name() << '#'
                   << j << "  normal " << m.normal << "  derinlik " << m.penetration;
                log.push_back(os.str());
            }
        }

        // Çizim
        std::ostringstream out;
        out << "\x1b[H" << bold() << "Aether2D canli prototip" << reset() << "   kare " << std::setw(4) << frame + 1
            << '/' << g_opt.frames << "   cisim " << actors.size() << "\n+" << std::string(cv.cols, '-') << "+\n";
        for (int r = 0; r < cv.rows; ++r) {
            out << '|';
            for (int c = 0; c < cv.cols; ++c) {
                const Vector2D p{(static_cast<float>(c) + 0.5f) * cv.worldW / static_cast<float>(cv.cols),
                                 cv.worldH - (static_cast<float>(r) + 0.5f) * cv.worldH / static_cast<float>(cv.rows)};
                char ch = ' ';
                bool isHit = false;
                for (std::size_t k = 0; k < actors.size(); ++k) {
                    if (actors[k].body.collider()->containsPoint(p)) {
                        ch = actors[k].glyph;
                        isHit = isHit || hit[k];
                    }
                }
                if (ch == ' ') {
                    out << ' ';
                } else if (isHit) {
                    out << red() << ch << reset();
                } else {
                    out << cyan() << ch << reset();
                }
            }
            out << "|\n";
        }
        out << '+' << std::string(cv.cols, '-') << "+\n";
        out << "Bu karede carpisma: " << log.size() << "   toplam: " << totalHits << "   AABB testi: " << aabbTests
            << "   dar faz testi: " << narrowTests << "\x1b[K\n";
        for (std::size_t k = 0; k < 4; ++k) {
            out << (k < log.size() ? log[k] : std::string()) << "\x1b[K\n";
        }
        std::cout << out.str() << std::flush;
        std::this_thread::sleep_for(std::chrono::milliseconds(33));
    }

    std::cout << "\nAABB on elemesi sayesinde " << aabbTests << " cift testinin yalnizca " << narrowTests
              << " tanesi pahali dar faza girdi (%" << std::fixed << std::setprecision(1)
              << 100.0 * static_cast<double>(narrowTests) / static_cast<double>(aabbTests) << ").\n"
              << std::defaultfloat;
}

} // namespace

int main(int argc, char** argv) {
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--auto") == 0) {
            g_opt.autoMode = true;
        } else if (std::strcmp(argv[i], "--no-color") == 0) {
            g_opt.color = false;
        } else if (std::strcmp(argv[i], "--frames") == 0 && i + 1 < argc) {
            g_opt.frames = std::atoi(argv[++i]);
        }
    }

    std::cout << bold() << "Aether2D v0.5 — C++ Nesne Yonelimli 2B Kati Cisim Fizik Motoru (Vize prototipi)" << reset()
              << '\n';

    try {
        mathSection();
        pause();
        freeFallSection();
        pause();
        dispatchSection();
        pause();
        liveSection();
    } catch (const std::exception& e) {
        std::cerr << "Beklenmeyen hata: " << e.what() << '\n';
        return 1;
    }
    std::cout << "\nDemo tamamlandi.\n";
    return 0;
}
