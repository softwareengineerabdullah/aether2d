#include "aether/dynamics/ImpulseSolver.hpp"

#include <cmath>

#include "aether/core/Exceptions.hpp"
#include "aether/dynamics/RigidBody.hpp"

namespace aether {

ImpulseSolver::ImpulseSolver(const Settings& s) {
    setSettings(s);
}

void ImpulseSolver::setSettings(const Settings& s) {
    if (s.iterations < 1) throw InvalidPhysicsParameterException("iterations", static_cast<float>(s.iterations), "en az 1");
    if (s.correctionPercent < 0.0f || s.correctionPercent > 1.0f)
        throw InvalidPhysicsParameterException("correctionPercent", s.correctionPercent, "[0, 1] araliginda olmali");
    if (s.penetrationSlop < 0.0f) throw InvalidPhysicsParameterException("penetrationSlop", s.penetrationSlop, "negatif olamaz");
    settings_ = s;
}

namespace {

Vector2D relativeVelocity(const RigidBody& a, const RigidBody& b, const Vector2D& ra, const Vector2D& rb) {
    // Temas noktasındaki bağıl hız: v_B + ω_B×r_B − v_A − ω_A×r_A
    return b.velocity() + cross(b.angularVelocity(), rb) - a.velocity() - cross(a.angularVelocity(), ra);
}

// Bir yönde birim itmenin temas noktasında yarattığı hız değişiminin tersi
float effectiveInvMass(const RigidBody& a, const RigidBody& b, const Vector2D& ra, const Vector2D& rb,
                       const Vector2D& dir) {
    const float rac = ra.cross(dir);
    const float rbc = rb.cross(dir);
    return a.invMass() + b.invMass() + rac * rac * a.invInertia() + rbc * rbc * b.invInertia();
}

} // namespace

void ImpulseSolver::prepare(Contact& c) const {
    const RigidBody& a = *c.a;
    const RigidBody& b = *c.b;
    const CollisionManifold& m = c.manifold;
    const float e = std::fmin(a.material().restitution(), b.material().restitution());

    for (int i = 0; i < m.contactCount; ++i) {
        const Vector2D ra = m.contacts[i] - a.position();
        const Vector2D rb = m.contacts[i] - b.position();
        const float vn = relativeVelocity(a, b, ra, rb).dot(m.normal);
        // Hedef: çarpışma sonrası ayrılma hızı = −e·vn. Yavaş temaslarda (duran
        // cisim) sekme kapatılır; aksi hâlde zemindeki cisim titrer.
        //
        // vn, hiçbir itme uygulanmamış hızlardan ölçülmelidir. Bu yüzden warm
        // starting burada değil, tüm temaslar hazırlandıktan sonra warmStart()'ta
        // yapılır: aksi hâlde önceki temasların warm-start itmesi sonrakilere sahte
        // bir "çarpma hızı" gibi görünür ve duran yığına sekme hedefi konur.
        c.velocityBias[i] = (-vn > settings_.restitutionThreshold) ? -e * vn : 0.0f;
        if (!settings_.warmStarting) {
            c.normalImpulse[i] = 0.0f;
            c.tangentImpulse[i] = 0.0f;
        }
    }
}

void ImpulseSolver::warmStart(Contact& c) const {
    if (!settings_.warmStarting) return;
    RigidBody& a = *c.a;
    RigidBody& b = *c.b;
    const CollisionManifold& m = c.manifold;
    const Vector2D t = m.normal.perpendicular();
    for (int i = 0; i < m.contactCount; ++i) {
        // Geçen adımın toplam itmesi bu adımın başlangıç tahminidir. Duran bir
        // yığında itmeler adımdan adıma neredeyse aynı kaldığı için çözücü
        // sıfırdan değil, çözüme çok yakın bir noktadan başlar.
        const Vector2D p = m.normal * c.normalImpulse[i] + t * c.tangentImpulse[i];
        a.applyImpulse(-p, m.contacts[i] - a.position());
        b.applyImpulse(p, m.contacts[i] - b.position());
    }
}

void ImpulseSolver::resolve(Contact& c) const {
    RigidBody& a = *c.a;
    RigidBody& b = *c.b;
    const CollisionManifold& m = c.manifold;
    if (a.invMass() + b.invMass() == 0.0f) return;     // iki statik cisim

    // Malzemelerin birleşimi: sürtünmede geometrik ortalama
    const float mu = std::sqrt(a.material().friction() * b.material().friction());
    const Vector2D& n = m.normal;

    for (int i = 0; i < m.contactCount; ++i) {
        const Vector2D ra = m.contacts[i] - a.position();
        const Vector2D rb = m.contacts[i] - b.position();

        // Normal itme. Kısıt adımlık değere değil BİRİKMİŞ toplama uygulanır:
        // toplam itme hiçbir zaman çekme (negatif) olamaz, ama bir iterasyon önceki
        // fazlalığı geri alabilir. Böylece yığınlarda ağırlık aşağıya doğru yayılır.
        const float vn = relativeVelocity(a, b, ra, rb).dot(n);
        float dPn = (c.velocityBias[i] - vn) / effectiveInvMass(a, b, ra, rb, n);
        const float oldPn = c.normalImpulse[i];
        c.normalImpulse[i] = std::fmax(oldPn + dPn, 0.0f);
        dPn = c.normalImpulse[i] - oldPn;
        a.applyImpulse(-n * dPn, ra);
        b.applyImpulse(n * dPn, rb);

        // Sürtünme: teğet yönde, Coulomb sınırı |Pt| <= μ·Pn (yine birikmiş toplam üzerinde)
        const Vector2D t = n.perpendicular();
        const float vt = relativeVelocity(a, b, ra, rb).dot(t);
        float dPt = -vt / effectiveInvMass(a, b, ra, rb, t);
        const float maxFriction = mu * c.normalImpulse[i];
        const float oldPt = c.tangentImpulse[i];
        c.tangentImpulse[i] = std::fmax(-maxFriction, std::fmin(oldPt + dPt, maxFriction));
        dPt = c.tangentImpulse[i] - oldPt;
        a.applyImpulse(-t * dPt, ra);
        b.applyImpulse(t * dPt, rb);
    }
}

void ImpulseSolver::solve(Contact& c) const {
    prepare(c);
    warmStart(c);
    for (int it = 0; it < settings_.iterations; ++it) resolve(c);
}

void ImpulseSolver::positionalCorrection(Contact& c) const {
    RigidBody& a = *c.a;
    RigidBody& b = *c.b;
    const float invMassSum = a.invMass() + b.invMass();
    if (invMassSum == 0.0f) return;

    const float depth = c.manifold.penetration - settings_.penetrationSlop;
    if (depth <= 0.0f) return;
    const Vector2D correction = c.manifold.normal * (depth / invMassSum * settings_.correctionPercent);
    a.translate(-correction * a.invMass());            // hafif cisim daha çok itilir
    b.translate(correction * b.invMass());
}

} // namespace aether
