#pragma once

#include <iosfwd>

namespace aether {

// 2B vektör. Değişmez kuralı (invariant) olmayan bir değer tipi olduğu için
// üyeleri public tutulmuştur; sık çağrılan işlemler constexpr/inline tanımlıdır.
class Vector2D {
public:
    float x{0.0f};
    float y{0.0f};

    constexpr Vector2D() = default;
    constexpr Vector2D(float x, float y) : x(x), y(y) {}

    // Aritmetik operatörler
    constexpr Vector2D operator+(const Vector2D& o) const { return {x + o.x, y + o.y}; }
    constexpr Vector2D operator-(const Vector2D& o) const { return {x - o.x, y - o.y}; }
    constexpr Vector2D operator-() const { return {-x, -y}; }
    constexpr Vector2D operator*(float s) const { return {x * s, y * s}; }
    constexpr Vector2D operator/(float s) const { return {x / s, y / s}; }

    Vector2D& operator+=(const Vector2D& o) { x += o.x; y += o.y; return *this; }
    Vector2D& operator-=(const Vector2D& o) { x -= o.x; y -= o.y; return *this; }
    Vector2D& operator*=(float s) { x *= s; y *= s; return *this; }

    // Kayan nokta hatasına karşı EPSILON toleranslı eşitlik
    bool operator==(const Vector2D& o) const;
    bool operator!=(const Vector2D& o) const { return !(*this == o); }

    // Vektör işlemleri
    constexpr float dot(const Vector2D& o) const { return x * o.x + y * o.y; }
    constexpr float cross(const Vector2D& o) const { return x * o.y - y * o.x; }
    constexpr float lengthSquared() const { return dot(*this); }
    float length() const;
    Vector2D normalized() const;                       // sıfır vektör için (0,0) döner
    constexpr Vector2D perpendicular() const { return {-y, x}; }

    static constexpr float EPSILON = 1e-6f;
};

constexpr Vector2D operator*(float s, const Vector2D& v) { return v * s; }

// ω × r : açısal hızın bir kol vektörüyle çapraz çarpımı (düzlemde vektör verir)
constexpr Vector2D cross(float w, const Vector2D& r) { return {-w * r.y, w * r.x}; }
// r × ω
constexpr Vector2D cross(const Vector2D& r, float w) { return {w * r.y, -w * r.x}; }

std::ostream& operator<<(std::ostream& os, const Vector2D& v);

// Akış çıktısı için: EPSILON'dan küçük kayan nokta artıklarını 0 yapar.
float printable(float v);

} // namespace aether
