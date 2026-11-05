#pragma once

#include <vector>

#include "aether/collision/CollisionManifold.hpp"
#include "aether/math/Vector2D.hpp"

// Şekilden bağımsız geometrik kesişim algoritmaları. Collider alt sınıfları
// Double Dispatch ile doğru algoritmayı seçer; buradaki fonksiyonlar yalnızca
// dünya koordinatlarındaki ham geometri ile çalışır.
//
// Tüm fonksiyonlarda dönen normal BİRİNCİ şekilden İKİNCİ şekle doğrudur.
namespace aether::algo {

CollisionManifold circleVsCircle(const Vector2D& centerA, float radiusA, const Vector2D& centerB, float radiusB);

// Konveks çokgen (CCW köşeler) ile daire.
CollisionManifold polygonVsCircle(const std::vector<Vector2D>& poly, const Vector2D& center, float radius);

// Ayrık Eksen Teoremi (SAT) ile iki konveks çokgen.
CollisionManifold polygonVsPolygon(const std::vector<Vector2D>& a, const std::vector<Vector2D>& b);

bool pointInConvexPolygon(const std::vector<Vector2D>& poly, const Vector2D& p);
Vector2D centroid(const std::vector<Vector2D>& poly);

} // namespace aether::algo
