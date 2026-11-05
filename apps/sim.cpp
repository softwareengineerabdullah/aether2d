// Aether2D — sahne oynatıcı (final uygulaması)
//
// Bir sahne dosyasını yükler ve terminalde canlı oynatır ya da başsız (headless)
// çalıştırıp telemetri CSV'si yazar.
//
//   aether_sim <sahne.txt> [secenekler]
//     --headless             çizim yok, en hızlı şekilde çalıştır
//     --duration S           süre (saniye; varsayılan sahnedeki 'sim duration')
//     --csv DOSYA            her adımın telemetrisini CSV'ye yaz
//     --broadphase brute|quadtree
//     --svg ONEK --at T1,T2  verilen anlarda ONEK_t<T>.svg anlık görüntüsü
//     --size SxY             terminal boyutu (varsayılan: pencere boyutu)
//     --fps N                çizim hızı (varsayılan 30)
//     --no-color             renksiz çıktı (ASCII)
//
// Terminalde her karakter hücresi '▀' (üst yarım blok) ile iki piksel gösterir:
// üst piksel ön plan, alt piksel arka plan rengidir (24 bit ANSI).

#include <sys/ioctl.h>
#include <unistd.h>

#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "aether/Aether2D.hpp"
#include "common/SceneView.hpp"

using namespace aether;
using Clock = std::chrono::steady_clock;

namespace {

volatile std::sig_atomic_t gStop = 0;
void onSignal(int) { gStop = 1; }

struct Options {
    std::string scene;
    bool headless{false};
    float duration{-1.0f};
    std::string csv;
    std::string broadphase;
    std::string svgPrefix;
    std::vector<float> svgTimes;
    int cols{0}, rows{0};
    int fps{30};
    bool color{true};
};

[[noreturn]] void usage(const char* msg) {
    if (msg) std::fprintf(stderr, "hata: %s\n\n", msg);
    std::fprintf(stderr,
                 "Kullanim: aether_sim <sahne.txt> [--headless] [--duration S] [--csv DOSYA]\n"
                 "                     [--broadphase brute|quadtree] [--svg ONEK --at T1,T2,...]\n"
                 "                     [--size SxY] [--fps N] [--no-color]\n");
    std::exit(2);
}

Options parseArgs(int argc, char** argv) {
    Options o;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        auto next = [&]() -> std::string {
            if (i + 1 >= argc) usage(("'" + a + "' bir deger bekliyor").c_str());
            return argv[++i];
        };
        if (a == "--headless") o.headless = true;
        else if (a == "--duration") o.duration = std::stof(next());
        else if (a == "--csv") o.csv = next();
        else if (a == "--broadphase") o.broadphase = next();
        else if (a == "--svg") o.svgPrefix = next();
        else if (a == "--at") {
            std::stringstream ss(next());
            for (std::string t; std::getline(ss, t, ',');) o.svgTimes.push_back(std::stof(t));
        } else if (a == "--size") {
            if (std::sscanf(next().c_str(), "%dx%d", &o.cols, &o.rows) != 2) usage("--size SxY biciminde olmali");
        } else if (a == "--fps") o.fps = std::max(1, std::atoi(next().c_str()));
        else if (a == "--no-color") o.color = false;
        else if (a == "-h" || a == "--help") usage(nullptr);
        else if (!a.empty() && a[0] == '-') usage(("bilinmeyen secenek: " + a).c_str());
        else o.scene = a;
    }
    if (o.scene.empty()) usage("sahne dosyasi verilmedi");
    if (o.broadphase != "" && o.broadphase != "brute" && o.broadphase != "quadtree")
        usage("--broadphase 'brute' ya da 'quadtree' olmali");
    return o;
}

// Terminal çizici: piksel tamponu → ANSI metni
class TerminalRenderer {
public:
    TerminalRenderer(int cols, int rows, const AABB& area, bool color)
        : cols_(cols), rows_(rows), color_(color), pixels_(static_cast<std::size_t>(cols * rows * 2)) {
        // En-boy oranını koruyarak sahneyi sığdır (yarım blok pikseli yaklaşık kare)
        const float pw = static_cast<float>(cols), ph = static_cast<float>(rows * 2);
        const float sw = area.max.x - area.min.x, sh = area.max.y - area.min.y;
        scale_ = std::fmin(pw / sw, ph / sh);
        const Vector2D c = area.center();
        origin_ = {c.x - pw / scale_ * 0.5f, c.y - ph / scale_ * 0.5f};
    }

    void draw(const PhysicsWorld& w, const std::string& hud, std::string& out) {
        const int W = cols_, H = rows_ * 2;
        std::fill(pixels_.begin(), pixels_.end(), Pixel{});
        for (const RigidBody* b : w.bodies()) {
            const Collider& c = *b->collider();
            const AABB box = c.computeAABB();
            const int x0 = std::max(0, static_cast<int>((box.min.x - origin_.x) * scale_));
            const int x1 = std::min(W - 1, static_cast<int>((box.max.x - origin_.x) * scale_));
            const int y0 = std::max(0, static_cast<int>((box.min.y - origin_.y) * scale_));
            const int y1 = std::min(H - 1, static_cast<int>((box.max.y - origin_.y) * scale_));
            const view::Rgb rgb = view::colorFor(*b);
            bool any = false;
            for (int py = y0; py <= y1; ++py) {
                for (int px = x0; px <= x1; ++px) {
                    const Vector2D p{origin_.x + (px + 0.5f) / scale_, origin_.y + (py + 0.5f) / scale_};
                    if (c.containsPoint(p)) {          // polimorfik nokta testi
                        set(px, py, rgb, b->isStatic());
                        any = true;
                    }
                }
            }
            // Pikselden küçük cisim kaybolmasın: merkezini boya
            if (!any) {
                const int px = static_cast<int>((b->position().x - origin_.x) * scale_);
                const int py = static_cast<int>((b->position().y - origin_.y) * scale_);
                if (px >= 0 && px < W && py >= 0 && py < H) set(px, py, rgb, b->isStatic());
            }
        }

        out.clear();
        out += "\x1b[H";                               // imleci başa al (ekranı silmeden)
        for (int row = 0; row < rows_; ++row) {
            const int top = H - 1 - row * 2, bottom = top - 1;   // dünya y'si yukarı, ekran aşağı
            if (color_) emitColorRow(top, bottom, out);
            else emitAsciiRow(top, bottom, out);
            out += color_ ? "\x1b[0m\n" : "\n";
        }
        out += hud;
        out += "\x1b[K";
    }

private:
    struct Pixel {
        bool on{false};
        bool solid{false};
        view::Rgb c{15, 23, 42};                       // arka plan
    };

    void set(int x, int y, const view::Rgb& c, bool solid) {
        Pixel& p = pixels_[static_cast<std::size_t>(y * cols_ + x)];
        p.on = true;
        p.solid = solid;
        p.c = c;
    }
    const Pixel& at(int x, int y) const { return pixels_[static_cast<std::size_t>(y * cols_ + x)]; }

    void emitColorRow(int top, int bottom, std::string& out) const {
        char buf[48];
        for (int x = 0; x < cols_; ++x) {
            const view::Rgb a = at(x, top).c, b = at(x, bottom).c;
            std::snprintf(buf, sizeof buf, "\x1b[38;2;%d;%d;%dm\x1b[48;2;%d;%d;%dm", a.r, a.g, a.b, b.r, b.g, b.b);
            out += buf;
            out += "\xe2\x96\x80";                     // '▀'
        }
    }

    void emitAsciiRow(int top, int bottom, std::string& out) const {
        for (int x = 0; x < cols_; ++x) {
            const Pixel &a = at(x, top), &b = at(x, bottom);
            if (a.solid || b.solid) out += '=';
            else if (a.on && b.on) out += '#';
            else if (a.on) out += '\'';
            else if (b.on) out += '.';
            else out += ' ';
        }
    }

    int cols_, rows_;
    bool color_;
    float scale_{1.0f};
    Vector2D origin_;
    std::vector<Pixel> pixels_;
};

std::string formatHud(const SceneInfo& info, const PhysicsWorld& w, float t, double stepMs) {
    const StepStats& s = w.lastStats();
    char buf[256];
    std::snprintf(buf, sizeof buf,
                  " %s | t=%5.2f s | cisim %zu | temas %d | %s %ld test | adim %.2f ms | enerji %.1f J | Ctrl+C: cikis",
                  info.name.c_str(), t, w.bodyCount(), s.contacts, w.broadPhase().name(), s.broadPhaseTests, stepMs,
                  s.kineticEnergy + s.potentialEnergy);
    return buf;
}

} // namespace

int main(int argc, char** argv) {
    const Options opt = parseArgs(argc, argv);

    PhysicsWorld world;
    SceneInfo info;
    try {
        info = SceneLoader::loadFile(opt.scene, world);
    } catch (const SceneParseException& e) {
        std::fprintf(stderr, "Sahne yuklenemedi: %s\n", e.what());
        return 1;
    }
    if (opt.broadphase == "brute") world.setBroadPhase(std::make_unique<BruteForceBroadPhase>());
    if (opt.broadphase == "quadtree") world.setBroadPhase(std::make_unique<QuadTreeBroadPhase>());
    const float duration = opt.duration > 0.0f ? opt.duration : info.duration;
    const int totalSteps = static_cast<int>(duration / info.dt + 0.5f);

    std::unique_ptr<TelemetryRecorder> telemetry;
    if (!opt.csv.empty()) telemetry = std::make_unique<TelemetryRecorder>(opt.csv);

    const AABB area = view::sceneBounds(world);
    std::vector<float> svgTimes = opt.svgTimes;
    std::size_t nextSvg = 0;
    auto maybeSvg = [&](float t) {
        while (!opt.svgPrefix.empty() && nextSvg < svgTimes.size() && t + 1e-4f >= svgTimes[nextSvg]) {
            char name[64];
            std::snprintf(name, sizeof name, "_t%.1f.svg", svgTimes[nextSvg]);
            view::writeSvg(opt.svgPrefix + name, world, area);
            ++nextSvg;
        }
    };

    std::signal(SIGINT, onSignal);
    std::unique_ptr<TerminalRenderer> renderer;
    if (!opt.headless) {
        int cols = opt.cols, rows = opt.rows;
        winsize ws{};
        if ((cols == 0 || rows == 0) && ioctl(STDOUT_FILENO, TIOCGWINSZ, &ws) == 0 && ws.ws_col > 0) {
            cols = ws.ws_col;
            rows = ws.ws_row - 2;
        }
        if (cols <= 0 || rows <= 0) {
            cols = 100;
            rows = 36;
        }
        renderer = std::make_unique<TerminalRenderer>(cols, rows, area, opt.color);
        std::fputs("\x1b[2J\x1b[?25l", stdout);        // ekranı sil, imleci gizle
    }

    const int stepsPerFrame = std::max(1, static_cast<int>(1.0f / (opt.fps * info.dt) + 0.5f));
    std::string frame;
    double sumMs = 0.0, maxMs = 0.0;
    auto nextFrame = Clock::now();
    maybeSvg(0.0f);
    int step = 0;
    for (; step < totalSteps && !gStop; ++step) {
        const auto t0 = Clock::now();
        world.step(info.dt);
        const double ms = std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
        sumMs += ms;
        maxMs = std::max(maxMs, ms);
        const float t = (step + 1) * info.dt;
        if (telemetry) telemetry->record(step + 1, t, world.lastStats(), ms);
        maybeSvg(t);

        if (renderer && (step + 1) % stepsPerFrame == 0) {
            renderer->draw(world, formatHud(info, world, t, ms), frame);
            std::fwrite(frame.data(), 1, frame.size(), stdout);
            std::fflush(stdout);
            nextFrame += std::chrono::microseconds(1000000 / opt.fps);
            std::this_thread::sleep_until(nextFrame);  // gerçek zamanlı oynat
        }
    }
    if (renderer) std::fputs("\x1b[0m\x1b[?25h\n", stdout);   // renkleri sıfırla, imleci göster

    const StepStats& s = world.lastStats();
    std::printf("%s: %d adim (%.2f s), %zu cisim | ort. adim %.3f ms, en uzun %.3f ms | son temas %d | enerji %.2f J\n",
                info.name.c_str(), step, step * info.dt, world.bodyCount(), sumMs / std::max(1, step), maxMs,
                s.contacts, s.kineticEnergy + s.potentialEnergy);
    if (telemetry) std::printf("Telemetri: %s (%zu satir)\n", telemetry->path().c_str(), telemetry->rows());
    if (!opt.svgPrefix.empty()) std::printf("SVG anlik goruntu: %zu dosya (%s_t*.svg)\n", nextSvg, opt.svgPrefix.c_str());
    return 0;
}
