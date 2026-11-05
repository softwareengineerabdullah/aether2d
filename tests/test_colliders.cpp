#include <memory>
#include <vector>

#include "TestFramework.hpp"
#include "aether/collision/BoxCollider.hpp"
#include "aether/collision/CircleCollider.hpp"
#include "aether/collision/PolygonCollider.hpp"
#include "aether/core/Exceptions.hpp"

using namespace aether;

namespace {
constexpr float PI = 3.14159265358979f;
}

TEST(Collider, soyut_sinif_uzerinden_polimorfizm) {
    std::vector<std::unique_ptr<Collider>> shapes;
    shapes.push_back(std::make_unique<CircleCollider>(1.0f));
    shapes.push_back(std::make_unique<BoxCollider>(2.0f, 3.0f));
    shapes.push_back(std::make_unique<PolygonCollider>(PolygonCollider::regular(6, 1.0f)));

    CHECK_NEAR(shapes[0]->area(), PI, 1e-5);
    CHECK_NEAR(shapes[1]->area(), 6.0, 1e-5);
    CHECK_NEAR(shapes[2]->area(), 1.5 * std::sqrt(3.0), 1e-4); // düzgün altıgen: (3√3/2) r²
    CHECK(shapes[0]->type() == ShapeType::Circle);
    CHECK(shapes[1]->type() == ShapeType::Box);
    CHECK(shapes[2]->type() == ShapeType::Polygon);
}

TEST(Collider, clone_derin_kopya_uretir) {
    BoxCollider box(2.0f, 1.0f);
    box.setTransform({{5.0f, 5.0f}, 0.0f});
    std::unique_ptr<Collider> copy = box.clone();
    CHECK(copy->type() == ShapeType::Box);
    CHECK(copy->transform().position == Vector2D(5.0f, 5.0f));
    CHECK_NEAR(copy->area(), 2.0, 1e-6);
}

TEST(CircleCollider, gecersiz_yaricap) {
    CHECK_THROWS(CircleCollider(0.0f), InvalidPhysicsParameterException);
    CHECK_THROWS(CircleCollider(-1.0f), InvalidPhysicsParameterException);
}

TEST(CircleCollider, aabb) {
    CircleCollider c(2.0f);
    const AABB box = c.computeAABB(Transform{{1.0f, 1.0f}, 0.7f});
    CHECK(box.min == Vector2D(-1.0f, -1.0f));
    CHECK(box.max == Vector2D(3.0f, 3.0f));
}

TEST(BoxCollider, koseler_ccw_sirali) {
    BoxCollider b(4.0f, 2.0f);
    const auto v = b.localVertices();
    float signedArea = 0.0f;
    for (std::size_t i = 0; i < 4; ++i) signedArea += v[i].cross(v[(i + 1) % 4]);
    CHECK(signedArea > 0.0f);                          // CCW → pozitif alan
    CHECK(v[0] == Vector2D(-2.0f, -1.0f));
}

TEST(BoxCollider, donuk_kutunun_aabb_si) {
    BoxCollider b(2.0f, 2.0f);
    const AABB a0 = b.computeAABB(Transform{{0.0f, 0.0f}, 0.0f});
    CHECK(a0.max == Vector2D(1.0f, 1.0f));
    const AABB a45 = b.computeAABB(Transform{{0.0f, 0.0f}, PI / 4.0f});
    CHECK_NEAR(a45.max.x, std::sqrt(2.0), 1e-5);      // köşegen yarısı
    CHECK_NEAR(a45.max.y, std::sqrt(2.0), 1e-5);
}

TEST(BoxCollider, gecersiz_boyut) {
    CHECK_THROWS(BoxCollider(0.0f, 1.0f), InvalidPhysicsParameterException);
    CHECK_THROWS(BoxCollider(1.0f, -3.0f), InvalidPhysicsParameterException);
}

TEST(PolygonCollider, agirlik_merkezi_orijine_tasinir) {
    // (0,0)-(4,0)-(4,2)-(0,2) dikdörtgeninin merkezi (2,1)
    PolygonCollider p({{0, 0}, {4, 0}, {4, 2}, {0, 2}});
    const auto& v = p.localVertices();
    CHECK(v[0] == Vector2D(-2.0f, -1.0f));
    CHECK_NEAR(p.area(), 8.0, 1e-5);
}

TEST(PolygonCollider, saat_yonu_verilirse_ccw_ye_cevrilir) {
    PolygonCollider p({{0, 0}, {0, 2}, {2, 2}, {2, 0}});  // CW
    CHECK_NEAR(p.area(), 4.0, 1e-5);
    const auto& v = p.localVertices();
    CHECK(v[0].cross(v[1]) > 0.0f);
}

TEST(PolygonCollider, konkav_ve_dejenere_reddedilir) {
    // Ok ucu biçimli içbükey çokgen
    CHECK_THROWS(PolygonCollider({{0, 0}, {4, 0}, {2, 1}, {4, 4}, {0, 4}}), InvalidPhysicsParameterException);
    CHECK_THROWS(PolygonCollider({{0, 0}, {1, 1}}), InvalidPhysicsParameterException);
    CHECK_THROWS(PolygonCollider({{0, 0}, {1, 1}, {2, 2}}), InvalidPhysicsParameterException); // doğrusal
}

TEST(PolygonCollider, kare_cokgen_kutu_ile_ayni_eylemsizlik) {
    PolygonCollider square({{-1, -1}, {1, -1}, {1, 1}, {-1, 1}});
    BoxCollider box(2.0f, 2.0f);
    CHECK_NEAR(square.inertia(5.0f), box.inertia(5.0f), 1e-4);
}

TEST(PolygonCollider, dunya_koordinatlari) {
    PolygonCollider tri({{0, 0}, {3, 0}, {0, 3}});     // merkez (1,1)
    tri.setTransform({{10.0f, 0.0f}, 0.0f});
    const auto w = tri.worldVertices();
    CHECK(w[0] == Vector2D(9.0f, -1.0f));
    const AABB box = tri.computeAABB();
    CHECK(box.min == Vector2D(9.0f, -1.0f));
    CHECK(box.max == Vector2D(12.0f, 2.0f));
}

TEST(AABB, ortusme_testi) {
    const AABB a{{0, 0}, {2, 2}};
    CHECK(a.overlaps({{1, 1}, {3, 3}}));
    CHECK(a.overlaps({{2, 0}, {3, 1}}));               // kenar teması
    CHECK(!a.overlaps({{2.1f, 0}, {3, 1}}));
    CHECK(a.contains({1, 1}));
    CHECK(a.center() == Vector2D(1.0f, 1.0f));
}

TEST(Collider, nokta_icerme_testi) {
    std::vector<std::unique_ptr<Collider>> shapes;
    shapes.push_back(std::make_unique<CircleCollider>(1.0f));
    shapes.push_back(std::make_unique<BoxCollider>(2.0f, 2.0f));
    shapes.push_back(std::make_unique<PolygonCollider>(PolygonCollider::regular(4, 1.0f)));
    for (auto& s : shapes) {
        s->setTransform({{5.0f, 5.0f}, PI / 4.0f});
        CHECK(s->containsPoint({5.0f, 5.0f}));
        CHECK(!s->containsPoint({7.0f, 5.0f}));
    }
    // 45° dönük 2x2 kutu: (5+1.3, 5) içeride (köşegen √2 ≈ 1.41)
    CHECK(shapes[1]->containsPoint({6.3f, 5.0f}));
    CHECK(!shapes[0]->containsPoint({6.3f, 5.0f}));
}

TEST(Collider, dis_hat_polimorfik) {
    std::vector<std::unique_ptr<Collider>> shapes;
    shapes.push_back(std::make_unique<CircleCollider>(1.0f));
    shapes.push_back(std::make_unique<BoxCollider>(2.0f, 1.0f));
    shapes.push_back(std::make_unique<PolygonCollider>(PolygonCollider::regular(5, 1.0f)));
    std::vector<Vector2D> out;
    const std::size_t expected[] = {16, 4, 5};
    for (std::size_t i = 0; i < shapes.size(); ++i) {
        shapes[i]->setTransform({{3.0f, 4.0f}, 0.3f});
        shapes[i]->worldOutline(out, 16);
        CHECK(out.size() == expected[i]);
        for (const Vector2D& p : out) CHECK(shapes[i]->computeAABB().contains(p));
    }
}
