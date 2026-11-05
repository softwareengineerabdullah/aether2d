// Aether2D — SDL2 görüntüleyici (isteğe bağlı; `make viewer`)
//
//   aether_viewer <sahne.txt> [--screenshot DOSYA.bmp --at T] [--tree]
//
// Tuşlar:  Boşluk duraklat/sürdür   S tek adım      R sahneyi baştan yükle
//          T QuadTree hücreleri      B geniş fazı değiştir (QuadTree <-> BruteForce)
//          F kamerayı cisimlerin şu anki konumuna sığdır
//          Sol tık kutu, sağ tık daire bırak       Esc/Q çıkış
// İstatistikler pencere başlığında gösterilir.

#include <SDL.h>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <string>
#include <vector>

#include "aether/Aether2D.hpp"
#include "common/SceneView.hpp"

using namespace aether;

namespace {

constexpr int WIDTH = 1280, HEIGHT = 720;

struct Camera {
    float scale{10.0f};
    Vector2D origin;                                   // ekranın sol-alt köşesinin dünya konumu

    Camera() = default;
    explicit Camera(const AABB& area) {
        const float sw = area.max.x - area.min.x, sh = area.max.y - area.min.y;
        scale = std::fmin(WIDTH / sw, HEIGHT / sh);
        const Vector2D c = area.center();
        origin = {c.x - WIDTH / scale * 0.5f, c.y - HEIGHT / scale * 0.5f};
    }
    SDL_FPoint toScreen(const Vector2D& p) const {
        return {(p.x - origin.x) * scale, HEIGHT - (p.y - origin.y) * scale};
    }
    Vector2D toWorld(int x, int y) const {
        return {origin.x + x / scale, origin.y + (HEIGHT - y) / scale};
    }
};

class Viewer {
public:
    explicit Viewer(std::string scene) : scenePath_(std::move(scene)) { reload(); }

    void reload() {
        world_ = std::make_unique<PhysicsWorld>();
        info_ = SceneLoader::loadFile(scenePath_, *world_);
        camera_ = Camera(view::sceneBounds(*world_, 2.0f));
        time_ = 0.0f;
        useBrute_ = false;
    }

    void fitCamera() { camera_ = Camera(view::sceneBounds(*world_, 2.0f)); }

    void step() {
        const auto t0 = std::chrono::steady_clock::now();
        world_->step(info_.dt);
        stepMs_ = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        time_ += info_.dt;
    }

    void toggleBroadPhase() {
        useBrute_ = !useBrute_;
        if (useBrute_) world_->setBroadPhase(std::make_unique<BruteForceBroadPhase>());
        else world_->setBroadPhase(std::make_unique<QuadTreeBroadPhase>());
    }

    void spawn(int x, int y, bool circle) {
        BodyDef d;
        if (circle) d.collider = std::make_unique<CircleCollider>(0.6f);
        else d.collider = std::make_unique<BoxCollider>(1.2f, 1.2f);
        d.position = camera_.toWorld(x, y);
        world_->createBody(std::move(d));
    }

    void render(SDL_Renderer* r, bool drawTree) {
        SDL_SetRenderDrawColor(r, 248, 250, 252, 255);
        SDL_RenderClear(r);

        if (drawTree) {
            // Görselleştirme için ayrı bir QuadTree kurulur; dünyanın stratejisine dokunulmaz
            treeView_.computePairs(world_->bodies(), scratchPairs_);
            SDL_SetRenderDrawColor(r, 148, 163, 184, 255);
            treeView_.tree().forEachNode([&](const AABB& b, int, bool leaf) {
                if (!leaf) return;
                const SDL_FPoint p0 = camera_.toScreen({b.min.x, b.max.y});
                const SDL_FPoint p1 = camera_.toScreen({b.max.x, b.min.y});
                const SDL_FRect rect{p0.x, p0.y, p1.x - p0.x, p1.y - p0.y};
                SDL_RenderDrawRectF(r, &rect);
            });
        }

        for (const RigidBody* b : world_->bodies()) {
            b->collider()->worldOutline(outline_, 20);   // polimorfik dış hat
            const view::Rgb c = view::colorFor(*b);
            const SDL_Color col{c.r, c.g, c.b, 255};
            // Konveks şekil: ağırlık merkezinden yelpaze üçgenleme
            verts_.clear();
            indices_.clear();
            verts_.push_back({camera_.toScreen(b->position()), col, {0, 0}});
            for (const Vector2D& p : outline_) verts_.push_back({camera_.toScreen(p), col, {0, 0}});
            const int n = static_cast<int>(outline_.size());
            for (int i = 0; i < n; ++i) {
                indices_.push_back(0);
                indices_.push_back(1 + i);
                indices_.push_back(1 + (i + 1) % n);
            }
            SDL_RenderGeometry(r, nullptr, verts_.data(), static_cast<int>(verts_.size()), indices_.data(),
                               static_cast<int>(indices_.size()));
            // Dönüşü görünür kılmak için merkezden ilk köşeye çizgi
            if (!b->isStatic()) {
                const SDL_FPoint p0 = camera_.toScreen(b->position()), p1 = camera_.toScreen(outline_.front());
                SDL_SetRenderDrawColor(r, 255, 255, 255, 160);
                SDL_RenderDrawLineF(r, p0.x, p0.y, p1.x, p1.y);
            }
        }
        SDL_RenderPresent(r);
    }

    std::string title(bool paused) const {
        const StepStats& s = world_->lastStats();
        char buf[256];
        std::snprintf(buf, sizeof buf, "Aether2D | %s | t=%.2f s | %zu cisim | %d temas | %s: %ld test | adim %.2f ms%s",
                      info_.name.c_str(), time_, world_->bodyCount(), s.contacts, world_->broadPhase().name(),
                      s.broadPhaseTests, stepMs_, paused ? " | DURAKLATILDI" : "");
        return buf;
    }

    float dt() const { return info_.dt; }
    float time() const { return time_; }

private:
    std::string scenePath_;
    std::unique_ptr<PhysicsWorld> world_;
    SceneInfo info_;
    Camera camera_;
    float time_{0.0f};
    double stepMs_{0.0};
    bool useBrute_{false};
    QuadTreeBroadPhase treeView_;
    std::vector<BodyPair> scratchPairs_;
    std::vector<Vector2D> outline_;
    std::vector<SDL_Vertex> verts_;
    std::vector<int> indices_;
};

int screenshot(Viewer& v, const std::string& path, float at, bool tree) {
    while (v.time() + 1e-4f < at) v.step();
    SDL_Window* win = SDL_CreateWindow("Aether2D", 0, 0, WIDTH, HEIGHT, SDL_WINDOW_HIDDEN);
    SDL_Surface* surface = SDL_CreateRGBSurfaceWithFormat(0, WIDTH, HEIGHT, 32, SDL_PIXELFORMAT_ARGB8888);
    SDL_Renderer* r = SDL_CreateSoftwareRenderer(surface);
    if (!win || !surface || !r) {
        std::fprintf(stderr, "SDL: %s\n", SDL_GetError());
        return 1;
    }
    SDL_SetRenderDrawBlendMode(r, SDL_BLENDMODE_BLEND);
    v.fitCamera();                                     // görüntü o anki sahneye odaklansın
    v.render(r, tree);
    const int rc = SDL_SaveBMP(surface, path.c_str());
    std::printf("%s (%.2f s) -> %s\n", rc == 0 ? "kaydedildi" : "kaydedilemedi", v.time(), path.c_str());
    SDL_DestroyRenderer(r);
    SDL_FreeSurface(surface);
    SDL_DestroyWindow(win);
    return rc == 0 ? 0 : 1;
}

} // namespace

int main(int argc, char** argv) {
    std::string scene, shot;
    float at = 0.0f;
    bool tree = false;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--screenshot" && i + 1 < argc) shot = argv[++i];
        else if (a == "--at" && i + 1 < argc) at = std::strtof(argv[++i], nullptr);
        else if (a == "--tree") tree = true;
        else scene = a;
    }
    if (scene.empty()) {
        std::fprintf(stderr, "Kullanim: aether_viewer <sahne.txt> [--screenshot DOSYA.bmp --at T] [--tree]\n");
        return 2;
    }
    if (SDL_Init(SDL_INIT_VIDEO) != 0) {
        std::fprintf(stderr, "SDL baslatilamadi: %s\n", SDL_GetError());
        return 1;
    }

    int rc = 0;
    try {
        Viewer v(scene);
        if (!shot.empty()) {
            rc = screenshot(v, shot, at, tree);
        } else {
            SDL_Window* win = SDL_CreateWindow("Aether2D", SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED, WIDTH, HEIGHT,
                                               SDL_WINDOW_ALLOW_HIGHDPI);
            SDL_Renderer* r = SDL_CreateRenderer(win, -1, SDL_RENDERER_ACCELERATED | SDL_RENDERER_PRESENTVSYNC);
            SDL_RenderSetLogicalSize(r, WIDTH, HEIGHT);
            SDL_SetRenderDrawBlendMode(r, SDL_BLENDMODE_BLEND);
            bool running = true, paused = false;
            Uint64 last = SDL_GetPerformanceCounter();
            double accumulator = 0.0;
            while (running) {
                for (SDL_Event e; SDL_PollEvent(&e);) {
                    if (e.type == SDL_QUIT) running = false;
                    if (e.type == SDL_KEYDOWN) {
                        switch (e.key.keysym.sym) {
                        case SDLK_ESCAPE:
                        case SDLK_q: running = false; break;
                        case SDLK_SPACE: paused = !paused; break;
                        case SDLK_s: v.step(); break;
                        case SDLK_r: v.reload(); break;
                        case SDLK_t: tree = !tree; break;
                        case SDLK_f: v.fitCamera(); break;
                        case SDLK_b: v.toggleBroadPhase(); break;
                        default: break;
                        }
                    }
                    if (e.type == SDL_MOUSEBUTTONDOWN) v.spawn(e.button.x, e.button.y, e.button.button == SDL_BUTTON_RIGHT);
                }
                // Sabit zaman adımı: gerçek geçen süre biriktirilir, dt'lik dilimlerle tüketilir
                const Uint64 now = SDL_GetPerformanceCounter();
                accumulator += static_cast<double>(now - last) / SDL_GetPerformanceFrequency();
                last = now;
                if (accumulator > 0.1) accumulator = 0.1;   // takılmada "ölüm sarmalı"na girme
                while (!paused && accumulator >= v.dt()) {
                    v.step();
                    accumulator -= v.dt();
                }
                if (paused) accumulator = 0.0;
                v.render(r, tree);
                SDL_SetWindowTitle(win, v.title(paused).c_str());
            }
            SDL_DestroyRenderer(r);
            SDL_DestroyWindow(win);
        }
    } catch (const std::exception& e) {
        std::fprintf(stderr, "%s\n", e.what());
        rc = 1;
    }
    SDL_Quit();
    return rc;
}
