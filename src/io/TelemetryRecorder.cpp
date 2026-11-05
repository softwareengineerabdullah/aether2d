#include "aether/io/TelemetryRecorder.hpp"

#include <stdexcept>

#include "aether/dynamics/PhysicsWorld.hpp"

namespace aether {

const char* TelemetryRecorder::header() {
    return "frame,time,bodies,pairs,contacts,broadphase_tests,quadtree_depth,nodes,kinetic,potential,total,step_ms,fps";
}

TelemetryRecorder::TelemetryRecorder(const std::string& path) : path_(path), out_(path) {
    if (!out_) throw std::runtime_error("Telemetri dosyasi acilamadi: " + path);
    out_ << header() << '\n';
}

void TelemetryRecorder::record(int frame, float time, const StepStats& s, double stepMs) {
    const double fps = stepMs > 0.0 ? 1000.0 / stepMs : 0.0;
    out_ << frame << ',' << time << ',' << s.bodies << ',' << s.candidatePairs << ',' << s.contacts << ','
         << s.broadPhaseTests << ',' << s.treeDepth << ',' << s.treeNodes << ',' << s.kineticEnergy << ','
         << s.potentialEnergy << ',' << (s.kineticEnergy + s.potentialEnergy) << ',' << stepMs << ',' << fps << '\n';
    ++rows_;
}

} // namespace aether
