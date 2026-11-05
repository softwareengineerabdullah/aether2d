#pragma once

#include <cstddef>
#include <memory>
#include <new>
#include <type_traits>
#include <utility>
#include <vector>

namespace aether {

// Sabit boyutlu nesneler için nesne havuzu (Object Pool).
//
// Bellek, ChunkSize'lık bloklar (chunk) halinde ayrılır ve bloklar asla taşınmaz;
// bu yüzden acquire() ile alınan işaretçi nesne serbest bırakılana kadar geçerli
// kalır (std::vector'den farkı). Serbest bırakılan yuva, yuvanın kendi içinde tutulan
// bir "serbest liste" (free list) bağına eklenir ve sonraki acquire() onu O(1)'de
// yeniden kullanır. Sonuç: ısınmadan sonra cisim oluşturup silmek heap'e dokunmaz.
//
// T'nin taşınabilir/kopyalanabilir olması gerekmez; yerinde (placement new) kurulur.
template <typename T, std::size_t ChunkSize = 256>
class ObjectPool {
    static_assert(ChunkSize > 0, "ChunkSize sifir olamaz");

public:
    struct Stats {
        std::size_t live{0};                           // şu an kullanımda
        std::size_t capacity{0};                       // ayrılmış toplam yuva
        std::size_t chunks{0};
        std::size_t peak{0};                           // en yüksek eşzamanlı kullanım
        std::size_t acquires{0};
        std::size_t reuses{0};                         // serbest listeden karşılanan acquire
    };

    ObjectPool() = default;
    ~ObjectPool() { releaseAll(); }

    ObjectPool(const ObjectPool&) = delete;
    ObjectPool& operator=(const ObjectPool&) = delete;

    template <typename... Args>
    T* acquire(Args&&... args) {
        if (!freeList_) grow();
        Slot* slot = freeList_;
        const bool reused = slot->everUsed;
        T* obj = ::new (static_cast<void*>(slot->storage)) T(std::forward<Args>(args)...);  // atarsa yuva serbest kalır
        freeList_ = slot->nextFree;
        slot->alive = true;
        slot->everUsed = true;
        ++stats_.live;
        ++stats_.acquires;
        if (reused) ++stats_.reuses;
        if (stats_.live > stats_.peak) stats_.peak = stats_.live;
        return obj;
    }

    // obj bu havuzdan gelmiş ve canlı olmalıdır.
    void release(T* obj) {
        if (!obj) return;
        Slot* slot = slotOf(obj);
        obj->~T();
        slot->alive = false;
        slot->nextFree = freeList_;
        freeList_ = slot;
        --stats_.live;
    }

    // Canlı tüm nesneleri yok eder; bellek bloklarını korur.
    void releaseAll() {
        freeList_ = nullptr;
        // Ters sırayla zincirle ki sonraki acquire() ilk yuvadan başlasın
        for (std::size_t c = chunks_.size(); c-- > 0;) {
            for (std::size_t i = ChunkSize; i-- > 0;) {
                Slot& s = chunks_[c][i];
                if (s.alive) {
                    reinterpret_cast<T*>(s.storage)->~T();
                    s.alive = false;
                }
                s.nextFree = freeList_;
                freeList_ = &s;
            }
        }
        stats_.live = 0;
    }

    // İstenen sayıda nesne için önceden yer ayırır.
    void reserve(std::size_t count) {
        while (stats_.capacity < count) grow();
    }

    template <typename F>
    void forEach(F&& f) {
        for (auto& chunk : chunks_)
            for (std::size_t i = 0; i < ChunkSize; ++i)
                if (chunk[i].alive) f(*reinterpret_cast<T*>(chunk[i].storage));
    }

    bool owns(const T* obj) const noexcept {
        const auto* p = reinterpret_cast<const unsigned char*>(obj);
        for (const auto& chunk : chunks_) {
            const auto* first = reinterpret_cast<const unsigned char*>(chunk.get());
            if (p >= first && p < first + sizeof(Slot) * ChunkSize) return true;
        }
        return false;
    }

    std::size_t size() const noexcept { return stats_.live; }
    const Stats& stats() const noexcept { return stats_; }

private:
    struct Slot {
        alignas(T) unsigned char storage[sizeof(T)];   // nesnenin kendisi ilk üyede
        Slot* nextFree{nullptr};
        bool alive{false};
        bool everUsed{false};
    };
    static_assert(std::is_standard_layout<Slot>::value, "Slot standart duzende olmali");

    void grow() {
        chunks_.push_back(std::make_unique<Slot[]>(ChunkSize));
        Slot* chunk = chunks_.back().get();
        for (std::size_t i = ChunkSize; i-- > 0;) {
            chunk[i].nextFree = freeList_;
            freeList_ = &chunk[i];
        }
        stats_.capacity += ChunkSize;
        stats_.chunks = chunks_.size();
    }

    static Slot* slotOf(T* obj) noexcept {
        // storage, Slot'un ilk üyesi: adresleri aynıdır (standart düzen)
        return reinterpret_cast<Slot*>(reinterpret_cast<unsigned char*>(obj));
    }

    std::vector<std::unique_ptr<Slot[]>> chunks_;
    Slot* freeList_{nullptr};
    Stats stats_;
};

} // namespace aether
