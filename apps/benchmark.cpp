// Aether2D — geniş faz kıyaslaması: BruteForce (O(N²)) ve QuadTree (O(N log N))
//
// Aynı rastgele sahnede iki strateji de çalıştırılır; bulunan aday çift sayılarının
// eşit olduğu doğrulanır, süre ve AABB karşılaştırma sayısı ölçülür.
// Kullanım: aether_benchmark [csv_dosyasi]   (varsayılan results/benchmark_broadphase.csv)

#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "aether/Aether2D.hpp"

using namespace aether;
using Clock = std::chrono::steady_clock;

namespace {

// Yoğunluk sabit kalsın diye alan N ile büyür (cisim başına ~6 m²)
std::vector<std::unique_ptr<RigidBody>> makeScene(int n, unsigned seed) {
    std::mt19937 rng(seed);
    const float side = std::sqrt(static_cast<float>(n) * 6.0f);
    std::uniform_real_distribution<float> pos(0.0f, side), size(0.3f, 0.8f), angle(0.0f, 6.28f);
    std::vector<std::unique_ptr<RigidBody>> bodies;
    for (int i = 0; i < n; ++i) {
        std::unique_ptr<Collider> c;
        if (i % 3 == 0) c = std::make_unique<CircleCollider>(size(rng));
        else if (i % 3 == 1) c = std::make_unique<BoxCollider>(size(rng) * 2, size(rng) * 2);
        else c = std::make_unique<PolygonCollider>(PolygonCollider::regular(5, size(rng)));
        auto b = std::make_unique<RigidBody>(std::move(c), 1.0f);
        b->setPosition({pos(rng), pos(rng)});
        b->setAngle(angle(rng));
        bodies.push_back(std::move(b));
    }
    return bodies;
}

struct Result {
    double ms;
    long tests;
    std::size_t pairs;
};

Result measure(BroadPhase& bp, const std::vector<RigidBody*>& bodies, int reps) {
    std::vector<BodyPair> pairs;
    bp.computePairs(bodies, pairs);                    // ısınma: bellek ayrılsın
    const auto t0 = Clock::now();
    for (int r = 0; r < reps; ++r) bp.computePairs(bodies, pairs);
    const double ms = std::chrono::duration<double, std::milli>(Clock::now() - t0).count() / reps;
    return {ms, bp.lastTests(), pairs.size()};
}

} // namespace

int main(int argc, char** argv) {
    const std::string csvPath = argc > 1 ? argv[1] : "results/benchmark_broadphase.csv";
    std::ofstream csv(csvPath);
    if (!csv) {
        std::fprintf(stderr, "CSV dosyasi acilamadi: %s\n", csvPath.c_str());
        return 1;
    }
    csv << "N,brute_ms,quadtree_ms,speedup,brute_tests,quadtree_tests,pairs,tree_depth,tree_nodes\n";

    std::printf("Genis faz kiyaslamasi (ayni sahne, ayni aday ciftler)\n\n");
    std::printf("      N   BruteForce (ms)   QuadTree (ms)   hizlanma   brute test     quad test   cift   derinlik\n");
    std::printf("  -----   ---------------   -------------   --------   -----------   ----------   -----  --------\n");

    for (int n : {100, 250, 500, 1000, 2000, 4000, 8000, 16000}) {
        auto owned = makeScene(n, 2026u);
        std::vector<RigidBody*> bodies;
        for (auto& b : owned) bodies.push_back(b.get());

        BruteForceBroadPhase brute;
        QuadTreeBroadPhase quad;
        const int reps = n <= 1000 ? 50 : (n <= 4000 ? 10 : 3);
        const Result rb = measure(brute, bodies, reps);
        const Result rq = measure(quad, bodies, reps * 4);
        if (rb.pairs != rq.pairs) {
            std::fprintf(stderr, "HATA: N=%d icin cift sayilari farkli (%zu / %zu)\n", n, rb.pairs, rq.pairs);
            return 2;
        }
        const double speedup = rb.ms / rq.ms;
        std::printf("  %5d   %15.3f   %13.3f   %7.1fx   %11ld   %10ld   %5zu  %8d\n", n, rb.ms, rq.ms, speedup, rb.tests,
                    rq.tests, rq.pairs, quad.structureDepth());
        csv << n << ',' << rb.ms << ',' << rq.ms << ',' << speedup << ',' << rb.tests << ',' << rq.tests << ','
            << rq.pairs << ',' << quad.structureDepth() << ',' << quad.structureNodes() << '\n';
    }
    std::printf("\nSonuclar %s dosyasina yazildi.\n", csvPath.c_str());
    return 0;
}
