#pragma once

// Uygulamaların (aether_sim, aether_viewer, aether_deneyler) ortak çizim yardımcıları:
// sahne sınırı, cisim rengi ve SVG anlık görüntüsü. Yalnızca başlık (header-only).

#include <cmath>
#include <fstream>
#include <string>
#include <vector>

#include "aether/Aether2D.hpp"

namespace view {

struct Rgb {
    unsigned char r, g, b;
};

// Statik cisimler gri; dinamikler şekle göre renkli. Kimliğe göre hafif ton farkı,
// yan yana duran aynı tür cisimlerin ayırt edilmesini sağlar.
inline Rgb colorFor(const aether::RigidBody& b) {
    if (b.isStatic()) return {71, 85, 105};
    Rgb base{};
    switch (b.collider()->type()) {
    case aether::ShapeType::Circle: base = {37, 99, 235}; break;
    case aether::ShapeType::Box: base = {8, 145, 178}; break;
    case aether::ShapeType::Polygon: base = {124, 58, 237}; break;
    }
    const int shade = static_cast<int>(b.id() % 5) * 9 - 18;   // −18 .. +18
    auto clamp = [](int v) { return static_cast<unsigned char>(v < 0 ? 0 : (v > 255 ? 255 : v)); };
    return {clamp(base.r + shade), clamp(base.g + shade), clamp(base.b + shade)};
}

inline std::string hex(const Rgb& c) {
    static const char* digits = "0123456789ABCDEF";
    std::string s = "#";
    for (unsigned char v : {c.r, c.g, c.b}) {
        s += digits[v >> 4];
        s += digits[v & 15];
    }
    return s;
}

// Tüm cisimleri kapsayan kutu, kenarlarda pay bırakılmış.
inline aether::AABB sceneBounds(const aether::PhysicsWorld& w, float margin = 1.0f) {
    aether::AABB box{{0, 0}, {1, 1}};
    bool first = true;
    for (const aether::RigidBody* b : w.bodies()) {
        const aether::AABB a = b->collider()->computeAABB();
        if (first) {
            box = a;
            first = false;
            continue;
        }
        box.min.x = std::fmin(box.min.x, a.min.x);
        box.min.y = std::fmin(box.min.y, a.min.y);
        box.max.x = std::fmax(box.max.x, a.max.x);
        box.max.y = std::fmax(box.max.y, a.max.y);
    }
    box.min -= aether::Vector2D{margin, margin};
    box.max += aether::Vector2D{margin, margin};
    return box;
}

// Dünyayı SVG olarak yazar. tree verilirse QuadTree yaprak hücreleri de çizilir.
inline void writeSvg(const std::string& path, const aether::PhysicsWorld& w, const aether::AABB& area,
                     const aether::QuadTree* tree = nullptr, float pixelsPerMeter = 10.0f) {
    const float sc = pixelsPerMeter;
    const float W = (area.max.x - area.min.x) * sc, H = (area.max.y - area.min.y) * sc;
    auto X = [&](float v) { return (v - area.min.x) * sc; };
    auto Y = [&](float v) { return H - (v - area.min.y) * sc; };

    std::ofstream svg(path);
    svg << "<svg xmlns='http://www.w3.org/2000/svg' viewBox='0 0 " << W << ' ' << H << "'>\n"
        << "<rect x='0' y='0' width='" << W << "' height='" << H << "' fill='#F8FAFC'/>\n";
    if (tree) {
        tree->forEachNode([&](const aether::AABB& b, int, bool leaf) {
            if (!leaf) return;
            svg << "<rect x='" << X(b.min.x) << "' y='" << Y(b.max.y) << "' width='" << (b.max.x - b.min.x) * sc
                << "' height='" << (b.max.y - b.min.y) * sc << "' fill='none' stroke='#94A3B8' stroke-width='0.8'/>\n";
        });
    }
    std::vector<aether::Vector2D> outline;
    for (const aether::RigidBody* b : w.bodies()) {
        b->collider()->worldOutline(outline);          // polimorfik: tür sorgusu yok
        svg << "<polygon points='";
        for (const aether::Vector2D& p : outline) svg << X(p.x) << ',' << Y(p.y) << ' ';
        svg << "' fill='" << hex(colorFor(*b)) << "' fill-opacity='0.85'/>\n";
    }
    svg << "</svg>\n";
}

} // namespace view
