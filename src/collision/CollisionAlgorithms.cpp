#include "aether/collision/CollisionAlgorithms.hpp"

#include <cmath>
#include <limits>
#include <ostream>

namespace aether {

std::ostream& operator<<(std::ostream& os, const CollisionManifold& m) {
    if (!m.colliding) {
        return os << "{ carpisma yok }";
    }
    os << "{ normal: " << m.normal << ", derinlik: " << m.penetration << ", temas:";
    for (int i = 0; i < m.contactCount; ++i) os << ' ' << m.contacts[i];
    return os << " }";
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

// a'nın her yüzü için b'nin o yüze en çok giren köşesinin işaretli uzaklığı;
// en büyüğü (en az iç içe geçme) döner. Pozitif değer ayırıcı eksen demektir.
float findAxisLeastPenetration(const std::vector<Vector2D>& a, const std::vector<Vector2D>& b, std::size_t& face) {
    float best = std::numeric_limits<float>::lowest();
    for (std::size_t i = 0; i < a.size(); ++i) {
        const Vector2D n = edgeNormal(a, i);
        const float d = n.dot(support(b, -n) - a[i]);
        if (d > best) {
            best = d;
            face = i;
        }
    }
    return best;
}

// [in0, in1] doğru parçasını n·p <= c yarı düzlemine kırpar.
int clipSegment(const Vector2D in[2], Vector2D out[2], const Vector2D& n, float c) {
    int count = 0;
    const float d0 = n.dot(in[0]) - c;
    const float d1 = n.dot(in[1]) - c;
    if (d0 <= 0.0f) out[count++] = in[0];
    if (d1 <= 0.0f) out[count++] = in[1];
    if (d0 * d1 < 0.0f && count < 2) {
        const float alpha = d0 / (d0 - d1);
        out[count++] = in[0] + (in[1] - in[0]) * alpha;
    }
    return count;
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
    m.addContact(centerA + m.normal * (radiusA - m.penetration * 0.5f));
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
        m.addContact(center - m.normal * radius);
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
    m.addContact(closest);
    return m;
}

CollisionManifold polygonVsPolygon(const std::vector<Vector2D>& a, const std::vector<Vector2D>& b) {
    // 1) SAT: iki şeklin yüz normallerinde ayırıcı eksen ara
    std::size_t faceA = 0, faceB = 0;
    const float sepA = findAxisLeastPenetration(a, b, faceA);
    if (sepA >= 0.0f) return CollisionManifold::none();
    const float sepB = findAxisLeastPenetration(b, a, faceB);
    if (sepB >= 0.0f) return CollisionManifold::none();

    // 2) Referans yüz: daha az iç içe geçen (ayrılması büyük) eksen. Karşılaştırma
    //    sıradan bağımsızdır; a.check(b) ve b.check(a) aynı yüzü seçer.
    const bool flip = sepB > sepA;
    const std::vector<Vector2D>& ref = flip ? b : a;
    const std::vector<Vector2D>& inc = flip ? a : b;
    const std::size_t refFace = flip ? faceB : faceA;

    const Vector2D refNormal = edgeNormal(ref, refFace);
    const Vector2D v1 = ref[refFace];
    const Vector2D v2 = ref[(refFace + 1) % ref.size()];

    // 3) Olay (incident) yüzü: referans normale en ters bakan kenar
    std::size_t incFace = 0;
    float minDot = std::numeric_limits<float>::max();
    for (std::size_t i = 0; i < inc.size(); ++i) {
        const float d = edgeNormal(inc, i).dot(refNormal);
        if (d < minDot) {
            minDot = d;
            incFace = i;
        }
    }
    const Vector2D incEdge[2] = {inc[incFace], inc[(incFace + 1) % inc.size()]};

    // 4) Olay kenarını referans yüzün iki yan düzlemine göre kırp (clipping)
    const Vector2D tangent = (v2 - v1).normalized();
    Vector2D clip1[2], clip2[2];
    if (clipSegment(incEdge, clip1, -tangent, -tangent.dot(v1)) < 2) return CollisionManifold::none();
    if (clipSegment(clip1, clip2, tangent, tangent.dot(v2)) < 2) return CollisionManifold::none();

    // 5) Referans yüzün arkasında kalan noktalar temas noktasıdır
    CollisionManifold m;
    for (const Vector2D& p : clip2) {
        const float separation = refNormal.dot(p - v1);
        if (separation <= 0.0f) {
            m.addContact(p);
            m.penetration = std::fmax(m.penetration, -separation);
        }
    }
    if (m.contactCount == 0) return CollisionManifold::none();

    m.colliding = true;
    m.normal = flip ? -refNormal : refNormal;          // daima A'dan B'ye
    return m;
}

} // namespace algo
} // namespace aether
