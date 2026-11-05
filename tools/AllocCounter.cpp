#include "AllocCounter.hpp"

#include <atomic>
#include <cstdlib>
#include <new>

namespace {
std::atomic<std::size_t> gCount{0};
std::atomic<std::size_t> gBytes{0};

void* countedAlloc(std::size_t size) {
    gCount.fetch_add(1, std::memory_order_relaxed);
    gBytes.fetch_add(size, std::memory_order_relaxed);
    if (void* p = std::malloc(size == 0 ? 1 : size)) return p;
    throw std::bad_alloc();
}
} // namespace

namespace alloc_counter {
std::size_t allocations() noexcept { return gCount.load(std::memory_order_relaxed); }
std::size_t bytes() noexcept { return gBytes.load(std::memory_order_relaxed); }
} // namespace alloc_counter

void* operator new(std::size_t size) { return countedAlloc(size); }
void* operator new[](std::size_t size) { return countedAlloc(size); }
void operator delete(void* p) noexcept { std::free(p); }
void operator delete[](void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }
void operator delete[](void* p, std::size_t) noexcept { std::free(p); }
