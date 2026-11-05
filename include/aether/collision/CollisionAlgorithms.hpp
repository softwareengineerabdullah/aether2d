#pragma once

#include "aether/collision/CollisionManifold.hpp"
#include "aether/collision/VertexBuffer.hpp"
#include "aether/math/Vector2D.hpp"

// Şekilden bağımsız geometrik kesişim algoritmaları. Collider alt sınıfları
// Double Dispatch ile doğru algoritmayı seçer; buradaki fonksiyonlar yalnızca
// dünya koordinatlarındaki ham geometri ile çalışır.
//
// Köşeler PolygonView ile alınır: vector, array ya da VertexBuffer kopyalanmadan
// verilebilir.
//
// Tüm fonksiyonlarda dönen normal BİRİNCİ şekilden İKİNCİ şekle doğrudur.
namespace aether::algo {

CollisionManifold circleVsCircle(const Vector2D& centerA, float radiusA, const Vector2D& centerB, float radiusB);

// Konveks çokgen (CCW köşeler) ile daire.
CollisionManifold polygonVsCircle(PolygonView poly, const Vector2D& center, float radius);

// Ayrık Eksen Teoremi (SAT) ile iki konveks çokgen.
CollisionManifold polygonVsPolygon(PolygonView a, PolygonView b);

bool pointInConvexPolygon(PolygonView poly, const Vector2D& p);
Vector2D centroid(PolygonView poly);

} // namespace aether::algo
