#pragma once

#include <array>
#include <cstddef>
#include <vector>

#include "aether/math/Vector2D.hpp"

namespace aether {

// Bir çokgenin en fazla köşe sayısı. Sabit üst sınır sayesinde dünya koordinatındaki
// köşeler yığında (stack) tutulur ve çarpışma testi heap'e hiç dokunmaz.
constexpr std::size_t MAX_POLYGON_VERTICES = 16;

// Sabit kapasiteli köşe tamponu (heap ayırmaz).
class VertexBuffer {
public:
    void clear() noexcept { size_ = 0; }
    void push(const Vector2D& v) noexcept { data_[size_++] = v; }   // kapasite yapıcıda doğrulanır

    std::size_t size() const noexcept { return size_; }
    const Vector2D* data() const noexcept { return data_.data(); }
    const Vector2D& operator[](std::size_t i) const noexcept { return data_[i]; }
    const Vector2D* begin() const noexcept { return data_.data(); }
    const Vector2D* end() const noexcept { return data_.data() + size_; }

private:
    std::array<Vector2D, MAX_POLYGON_VERTICES> data_{};
    std::size_t size_{0};
};

// Köşe dizisine sahip olmayan, kopyasız salt-okunur görünüm (C++20'deki
// std::span<const Vector2D> karşılığı). Algoritmalar köşelerin nerede
// durduğunu (vector, array, VertexBuffer) bilmeden çalışır.
class PolygonView {
public:
    PolygonView(const Vector2D* data, std::size_t size) noexcept : data_(data), size_(size) {}
    PolygonView(const std::vector<Vector2D>& v) noexcept : data_(v.data()), size_(v.size()) {}
    PolygonView(const VertexBuffer& b) noexcept : data_(b.data()), size_(b.size()) {}
    template <std::size_t N>
    PolygonView(const std::array<Vector2D, N>& a) noexcept : data_(a.data()), size_(N) {}

    std::size_t size() const noexcept { return size_; }
    const Vector2D& operator[](std::size_t i) const noexcept { return data_[i]; }
    const Vector2D& front() const noexcept { return data_[0]; }
    const Vector2D* begin() const noexcept { return data_; }
    const Vector2D* end() const noexcept { return data_ + size_; }

private:
    const Vector2D* data_;
    std::size_t size_;
};

} // namespace aether
