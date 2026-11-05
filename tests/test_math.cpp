#include <sstream>

#include "TestFramework.hpp"
#include "aether/math/Matrix2x2.hpp"
#include "aether/math/Transform.hpp"
#include "aether/math/Vector2D.hpp"

using namespace aether;

namespace {
constexpr float PI = 3.14159265358979f;
}

TEST(Vector2D, toplama_cikarma) {
    const Vector2D a{1.0f, 2.0f}, b{3.0f, -4.0f};
    CHECK(a + b == Vector2D(4.0f, -2.0f));
    CHECK(a - b == Vector2D(-2.0f, 6.0f));
    CHECK(-a == Vector2D(-1.0f, -2.0f));
}

TEST(Vector2D, skaler_carpim_bolme) {
    const Vector2D a{1.5f, -2.0f};
    CHECK(a * 2.0f == Vector2D(3.0f, -4.0f));
    CHECK(2.0f * a == a * 2.0f);                       // üye olmayan operatör
    CHECK(a / 0.5f == Vector2D(3.0f, -4.0f));
}

TEST(Vector2D, bilesik_atama) {
    Vector2D v{1.0f, 1.0f};
    v += {2.0f, 3.0f};
    CHECK(v == Vector2D(3.0f, 4.0f));
    v -= {1.0f, 1.0f};
    CHECK(v == Vector2D(2.0f, 3.0f));
    v *= 3.0f;
    CHECK(v == Vector2D(6.0f, 9.0f));
}

TEST(Vector2D, toleransli_esitlik) {
    CHECK(Vector2D(0.1f + 0.2f, 0.0f) == Vector2D(0.3f, 0.0f));
    CHECK(Vector2D(1.0f, 0.0f) != Vector2D(1.001f, 0.0f));
}

TEST(Vector2D, nokta_ve_capraz_carpim) {
    const Vector2D x{1.0f, 0.0f}, y{0.0f, 1.0f};
    CHECK_NEAR(x.dot(y), 0.0, 1e-6);
    CHECK_NEAR(x.cross(y), 1.0, 1e-6);                 // x × y = +z
    CHECK_NEAR(y.cross(x), -1.0, 1e-6);
    CHECK_NEAR(Vector2D(3, 4).dot(Vector2D(3, 4)), 25.0, 1e-6);
}

TEST(Vector2D, uzunluk_ve_normalize) {
    const Vector2D v{3.0f, 4.0f};
    CHECK_NEAR(v.length(), 5.0, 1e-6);
    CHECK_NEAR(v.lengthSquared(), 25.0, 1e-6);
    CHECK(v.normalized() == Vector2D(0.6f, 0.8f));
    CHECK(Vector2D{}.normalized() == Vector2D{});      // sıfır vektör güvenli
}

TEST(Vector2D, dik_vektor_ve_acisal_capraz) {
    const Vector2D r{2.0f, 0.0f};
    CHECK(r.perpendicular() == Vector2D(0.0f, 2.0f));
    CHECK(cross(3.0f, r) == Vector2D(0.0f, 6.0f));     // ω × r
}

TEST(Vector2D, constexpr_derleme_zamani) {
    constexpr Vector2D a{1.0f, 2.0f};
    constexpr Vector2D b = a * 2.0f + Vector2D{1.0f, 1.0f};
    static_assert(b.x == 3.0f && b.y == 5.0f, "constexpr aritmetik");
    static_assert(a.dot(b) == 13.0f, "constexpr dot");
    CHECK(true);
}

TEST(Vector2D, akis_operatoru) {
    std::ostringstream os;
    os << Vector2D(1.5f, -2.0f);
    CHECK(os.str() == "(1.5, -2)");
}

TEST(Matrix2x2, birim_matris) {
    const Matrix2x2 I;
    const Vector2D v{3.0f, -7.0f};
    CHECK(I * v == v);
    CHECK(I * I == I);
}

TEST(Matrix2x2, doksan_derece_dondurme) {
    const Matrix2x2 r = Matrix2x2::rotation(PI / 2.0f);
    CHECK(r * Vector2D(1.0f, 0.0f) == Vector2D(0.0f, 1.0f));
    CHECK(r * Vector2D(0.0f, 1.0f) == Vector2D(-1.0f, 0.0f));
}

TEST(Matrix2x2, transpoz_ters_dondurmedir) {
    const Matrix2x2 r = Matrix2x2::rotation(0.73f);
    CHECK(r * r.transpose() == Matrix2x2{});
    CHECK_NEAR(r.determinant(), 1.0, 1e-6);
}

TEST(Matrix2x2, matris_carpimi_aci_toplar) {
    const Matrix2x2 a = Matrix2x2::rotation(0.4f);
    const Matrix2x2 b = Matrix2x2::rotation(0.5f);
    CHECK(a * b == Matrix2x2::rotation(0.9f));
}

TEST(Transform, yerel_dunya_donusumu) {
    const Transform t{{10.0f, 5.0f}, PI / 2.0f};
    const Vector2D world = t.toWorld({1.0f, 0.0f});
    CHECK(world == Vector2D(10.0f, 6.0f));
    CHECK(t.toLocal(world) == Vector2D(1.0f, 0.0f));
}

TEST(Transform, gidis_donus_tutarliligi) {
    const Transform t{{-3.0f, 2.5f}, 1.234f};
    for (float x = -2.0f; x <= 2.0f; x += 0.5f) {
        const Vector2D p{x, x * 0.3f};
        CHECK(t.toLocal(t.toWorld(p)) == p);
    }
}
