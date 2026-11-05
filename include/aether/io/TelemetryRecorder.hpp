#pragma once

#include <cstddef>
#include <fstream>
#include <string>

namespace aether {

struct StepStats;

// Her simülasyon adımının ölçümlerini CSV dosyasına yazar (RAII: yıkıcıda kapanır).
//
// Sütunlar: frame, time, bodies, pairs, contacts, broadphase_tests, quadtree_depth,
// nodes, kinetic, potential, total, step_ms, fps
//
// fps, adımın kendi süresinden hesaplanan kuramsal hızdır (1000 / step_ms);
// çizim ve bekleme süresini içermez.
class TelemetryRecorder {
public:
    explicit TelemetryRecorder(const std::string& path);

    TelemetryRecorder(const TelemetryRecorder&) = delete;
    TelemetryRecorder& operator=(const TelemetryRecorder&) = delete;

    void record(int frame, float time, const StepStats& stats, double stepMs);
    void flush() { out_.flush(); }

    std::size_t rows() const noexcept { return rows_; }
    const std::string& path() const noexcept { return path_; }

    static const char* header();

private:
    std::string path_;
    std::ofstream out_;
    std::size_t rows_{0};
};

} // namespace aether
