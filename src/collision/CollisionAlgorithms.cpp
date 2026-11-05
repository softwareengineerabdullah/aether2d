#include "aether/collision/CollisionAlgorithms.hpp"

#include <cmath>
#include <limits>
#include <ostream>

namespace aether {

std::ostream& operator<<(std::ostream& os, const CollisionManifold& m) {
    if (!m.colliding) {
        return os << "{ carpisma yok }";
    }
    return os << "{ normal: " << m.normal << ", derinlik: " << m.penetration << ", temas: " << m.contact << " }";
}

namespace algo {

namespace {

// CCW sıralı çokgende i. kenarın dışa bakan birim normali
Vector2D edgeNormal(const std::vector<Vector2D>& poly, std::size_t i) {
    const Vector2D& v0 = poly[i];
    const Vector2D& v1 = poly[(i + 1) % poly.size()];
    const Vector2D e = v1 - v0;
    return Vector2D{e.y, -e.x}.normalized();
}

void project(const std::vector<Vector2D>& poly, const Vector2D& axis, float& outMin, float& outMax) {
    outMin = std::numeric_limits<float>::max();
    outMax = std::numeric_limits<float>::lowest();
    for (const Vector2D& v : poly) {
        const float p = v.dot(axis);
        if (p < outMin) outMin = p;
        if (p > outMax) outMax = p;
    }
}

// Verilen yönde en uçtaki köşe (support point)
Vector2D support(const std::vector<Vector2D>& poly, const Vector2D& dir) {
    Vector2D best = poly.front();
    float bestProj = best.dot(dir);
    for (const Vector2D& v : poly) {
        const float p = v.dot(dir);
        if (p > bestProj) {
            bestProj = p;
            best = v;
        }
    }
    return best;
}

// a'nın kenar normallerini dener; en küçük örtüşmeyi ve eksenini günceller.
// Ayırıcı eksen bulunursa false döner.
bool testAxes(const std::vector<Vector2D>& a, const std::vector<Vector2D>& b, float& minOverlap, Vector2D& bestAxis) {
    for (std::size_t i = 0; i < a.size(); ++i) {
        const Vector2D axis = edgeNormal(a, i);
        float minA, maxA, minB, maxB;
        project(a, axis, minA, maxA);
        project(b, axis, minB, maxB);
        const float overlap = std::fmin(maxA, maxB) - std::fmax(minA, minB);
        if (overlap <= 0.0f) {
            return false;
        }
        if (overlap < minOverlap) {
            minOverlap = overlap;
            bestAxis = axis;
        }
    }
    return true;
}

} // namespace

Vector2D centroid(const std::vector<Vector2D>& poly) {
    Vector2D sum;
    for (const Vector2D& v : poly) sum += v;
    return sum / static_cast<float>(poly.size());
}

bool pointInConvexPolygon(const std::vector<Vector2D>& poly, const Vector2D& p) {
    for (std::size_t i = 0; i < poly.size(); ++i) {
        if (edgeNormal(poly, i).dot(p - poly[i]) > Vector2D::EPSILON) {
            return false;
        }
    }
    return true;
}

CollisionManifold circleVsCircle(const Vector2D& centerA, float radiusA, const Vector2D& centerB, float radiusB) {
    const Vector2D d = centerB - centerA;
    const float r = radiusA + radiusB;
    const float distSq = d.lengthSquared();
    if (distSq >= r * r) {
        return CollisionManifold::none();
    }

    CollisionManifold m;
    m.colliding = true;
    const float dist = std::sqrt(distSq);
    if (dist > Vector2D::EPSILON) {
        m.normal = d / dist;
        m.penetration = r - dist;
    } else {
        // Merkezler çakışık: yön tanımsız, keyfi ama kararlı bir eksen seç
        m.normal = {1.0f, 0.0f};
        m.penetration = r;
    }
    m.contact = centerA + m.normal * (radiusA - m.penetration * 0.5f);
    return m;
}

CollisionManifold polygonVsCircle(const std::vector<Vector2D>& poly, const Vector2D& center, float radius) {
    // 1) Merkeze en yakın kenarı (en büyük ayrılma) bul
    float maxSeparation = std::numeric_limits<float>::lowest();
    std::size_t faceIndex = 0;
    for (std::size_t i = 0; i < poly.size(); ++i) {
        const float s = edgeNormal(poly, i).dot(center - poly[i]);
        if (s > radius) {
            return CollisionManifold::none();       // bu kenar normali ayırıcı eksen
        }
        if (s > maxSeparation) {
            maxSeparation = s;
            faceIndex = i;
        }
    }

    CollisionManifold m;
    // 2) Merkez çokgenin içindeyse en yakın yüzden dışarı it
    if (maxSeparation < 0.0f) {
        m.colliding = true;
        m.normal = edgeNormal(poly, faceIndex);
        m.penetration = radius - maxSeparation;
        m.contact = center - m.normal * radius;
        return m;
    }

    // 3) Merkez dışarıda: kenarlar üzerindeki en yakın noktayı bul
    Vector2D closest;
    float bestDistSq = std::numeric_limits<float>::max();
    for (std::size_t i = 0; i < poly.size(); ++i) {
        const Vector2D& a = poly[i];
        const Vector2D& b = poly[(i + 1) % poly.size()];
        const Vector2D ab = b - a;
        float t = (center - a).dot(ab) / ab.lengthSquared();
        t = std::fmax(0.0f, std::fmin(1.0f, t));
        const Vector2D q = a + ab * t;
        const float dSq = (center - q).lengthSquared();
        if (dSq < bestDistSq) {
            bestDistSq = dSq;
            closest = q;
        }
    }

    if (bestDistSq >= radius * radius) {
        return CollisionManifold::none();
    }
    const float dist = std::sqrt(bestDistSq);
    m.colliding = true;
    m.normal = dist > Vector2D::EPSILON ? (center - closest) / dist : edgeNormal(poly, faceIndex);
    m.penetration = radius - dist;
    m.contact = closest;
    return m;
}

CollisionManifold polygonVsPolygon(const std::vector<Vector2D>& a, const std::vector<Vector2D>& b) {
    float minOverlap = std::numeric_limits<float>::max();
    Vector2D axis;
    if (!testAxes(a, b, minOverlap, axis) || !testAxes(b, a, minOverlap, axis)) {
        return CollisionManifold::none();
    }

    // Normal A'dan B'ye baksın
    if ((centroid(b) - centroid(a)).dot(axis) < 0.0f) {
        axis = -axis;
    }

    CollisionManifold m;
    m.colliding = true;
    m.normal = axis;
    m.penetration = minOverlap;

    // Temas noktası: B'nin A'ya en çok giren köşesi, değilse A'nın B'ye giren köşesi
    const Vector2D deepestB = support(b, -axis);
    m.contact = pointInConvexPolygon(a, deepestB) ? deepestB : support(a, axis);
    return m;
}

} // namespace algo
} // namespace aether
