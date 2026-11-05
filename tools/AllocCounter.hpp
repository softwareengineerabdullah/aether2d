#pragma once

#include <cstddef>

// Global operator new/delete'i saran bellek ayırma sayacı (yalnızca ölçüm araçları
// ve testler bağlar; kütüphanenin kendisi bundan habersizdir).
namespace alloc_counter {

std::size_t allocations() noexcept;                    // program başından beri new çağrısı
std::size_t bytes() noexcept;                          // toplam istenen bayt

// Kapsam içindeki ayırmaları sayar.
class Scope {
public:
    Scope() noexcept : startCount_(allocations()), startBytes_(bytes()) {}
    std::size_t count() const noexcept { return allocations() - startCount_; }
    std::size_t byteCount() const noexcept { return bytes() - startBytes_; }

private:
    std::size_t startCount_;
    std::size_t startBytes_;
};

} // namespace alloc_counter
