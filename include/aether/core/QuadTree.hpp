#pragma once

#include <vector>

#include "aether/collision/AABB.hpp"

namespace aether {

struct QuadTreeSettings {
    int capacity{8};                                   // bölünmeden önce yapraktaki en fazla kayıt
    int maxDepth{10};
    // Bundan küçük hücre üretilmez. Kapasiteden fazla nesne aynı noktada üst üste
    // biniyorsa (sıkışık yığın) bölmek sayıyı azaltmaz, yalnızca kayıtları kopyalar;
    // bu sınır o durumda ağacın gereksiz derinleşmesini engeller.
    float minCellSize{0.0f};
};

// Bölge ağacı (QuadTree) ile uzamsal bölümleme.
//
// Nesneler yalnızca YAPRAKLARDA tutulur; çeyrek sınırına taşan bir nesne değdiği
// her yaprağa ayrı bir kayıt olarak eklenir. Bir yaprakta kayıt sayısı kapasiteyi
// aşınca yaprak dört alt düğüme (KB, KD, GB, GD) bölünür. Çift taramasında yalnızca
// aynı yapraktaki kayıtlar karşılaştırılır.
//
// Tekrarsız çift: iki nesne birden fazla ortak yaprakta bulunabilir. Çift yalnızca
// kutularının KESİŞİM bölgesinin sol-alt köşesini içeren yaprakta raporlanır; bu
// nokta tam olarak bir yaprağa düştüğü için ek bir küme/işaret yapısı gerekmez.
//
// Kök sınırının dışına taşan nesneler ayrı bir listede tutulur ve herkesle denenir.
//
// Bellek: düğümler, nesneler ve kayıtlar düz vektörlerde, indekslerle tutulur.
// reset() kapasiteyi korur; ağaç her karede yeniden kurulsa da ısınmadan sonra
// bellek ayrılmaz (8. hafta hedefi).
class QuadTree {
public:
    // İç içe struct'ın varsayılan üye değerleri, dış sınıf tamamlanmadan varsayılan
    // argümanda kullanılamadığı için ayar tipi sınıf dışında tanımlanmıştır.
    using Settings = QuadTreeSettings;

    explicit QuadTree(const AABB& bounds = {{0, 0}, {1, 1}}, const Settings& s = Settings{});

    void clear();
    void reset(const AABB& bounds);                    // temizle ve sınırları değiştir
    void setMinCellSize(float size) noexcept { settings_.minCellSize = size; }
    void insert(int id, const AABB& box);

    // Verilen bölgeyle örtüşen nesnelerin kimlikleri, tekrarsız (out önce temizlenmez)
    void query(const AABB& area, std::vector<int>& out) const;

    // AABB'leri örtüşen her çift için f(idA, idB) çağrılır; her çift tam bir kez.
    template <typename F>
    void forEachPair(F&& f) const;

    const AABB& bounds() const noexcept { return nodes_.front().bounds; }
    const Settings& settings() const noexcept { return settings_; }
    int nodeCount() const noexcept { return static_cast<int>(nodes_.size()); }
    int itemCount() const noexcept { return static_cast<int>(items_.size()); }
    int entryCount() const noexcept { return static_cast<int>(entries_.size()); }
    int depth() const noexcept { return maxDepthUsed_; }
    long lastPairTests() const noexcept { return pairTests_; }

    // Görselleştirme / rapor için düğüm sınırları
    template <typename F>
    void forEachNode(F&& f) const {
        for (const Node& n : nodes_) f(n.bounds, n.depth, n.firstChild < 0);
    }

private:
    struct Node {
        AABB bounds;
        int firstChild{-1};                            // dört çocuk ardışık: firstChild .. +3
        int firstEntry{-1};                            // yapraktaki kayıtların bağlı listesi
        int entryCount{0};
        int depth{0};
    };
    struct Item {
        int id;
        AABB box;
        bool outside;                                  // kök sınırına sığmadı
    };
    struct Entry {
        int item;                                      // items_ içindeki indeks
        int next;
    };

    void insertEntry(int node, int item);
    void split(int node);
    bool owns(const Node& n, const Vector2D& p) const; // yarı açık [min, max) sahiplik
    void queryNode(int node, const AABB& area, std::vector<int>& out) const;

    const Item& item(int i) const { return items_[static_cast<std::size_t>(i)]; }
    const Entry& entry(int i) const { return entries_[static_cast<std::size_t>(i)]; }
    const Node& node(int i) const { return nodes_[static_cast<std::size_t>(i)]; }

    Settings settings_;
    std::vector<Node> nodes_;
    std::vector<Item> items_;
    std::vector<Entry> entries_;
    std::vector<int> outside_;                         // kök sınırına sığmayan nesneler
    mutable std::vector<unsigned> queryMark_;          // query() tekrar ayıklaması
    mutable unsigned queryStamp_{0};
    mutable long pairTests_{0};
    int maxDepthUsed_{0};
};

// ---------------------------------------------------------------- şablon gövdesi

template <typename F>
void QuadTree::forEachPair(F&& f) const {
    pairTests_ = 0;

    // 1) Yapraklar: aynı yapraktaki kayıtlar
    for (const Node& n : nodes_) {
        if (n.firstChild >= 0) continue;
        for (int e = n.firstEntry; e != -1; e = entry(e).next) {
            const Item& a = item(entry(e).item);
            for (int g = entry(e).next; g != -1; g = entry(g).next) {
                const Item& b = item(entry(g).item);
                ++pairTests_;
                if (!a.box.overlaps(b.box)) continue;
                const Vector2D corner{a.box.min.x > b.box.min.x ? a.box.min.x : b.box.min.x,
                                      a.box.min.y > b.box.min.y ? a.box.min.y : b.box.min.y};
                if (owns(n, corner)) f(a.id, b.id);
            }
        }
    }

    // 2) Kök dışına taşanlar: herkesle. İki dışarıdaki nesnenin çifti yalnızca
    //    küçük indeksli olanın turunda raporlanır.
    for (int k : outside_) {
        const Item& a = item(k);
        for (std::size_t j = 0; j < items_.size(); ++j) {
            const Item& b = items_[j];
            if (static_cast<int>(j) == k || (b.outside && static_cast<int>(j) < k)) continue;
            ++pairTests_;
            if (a.box.overlaps(b.box)) f(a.id, b.id);
        }
    }
}

} // namespace aether
