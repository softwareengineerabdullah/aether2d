#pragma once

#include "aether/collision/CollisionManifold.hpp"

namespace aether {

class RigidBody;

// Dar fazdan çıkan bir temas: iki cisim ve aralarındaki manifold.
// Cisimlere sahip olmaz (non-owning).
struct Contact {
    RigidBody* a{nullptr};
    RigidBody* b{nullptr};
    CollisionManifold manifold;

    // Çözücünün durumu: her temas noktasında biriken normal/teğet itme ve sekme
    // için hedeflenen ayrılma hızı. Bir önceki adımdaki aynı temastan kopyalanan
    // itmeler warm starting ile başlangıç değeri olarak uygulanır.
    float normalImpulse[CollisionManifold::MAX_CONTACTS]{};
    float tangentImpulse[CollisionManifold::MAX_CONTACTS]{};
    float velocityBias[CollisionManifold::MAX_CONTACTS]{};
};

// İtme (impulse) tabanlı çarpışma çözücü (birikimli / sequential impulse yöntemi).
//   prepare():              adım başında bir kez: sekme hedefini hesaplar (hızlara dokunmaz)
//   warmStart():            TÜM temaslar hazırlandıktan sonra: geçen adımın itmesini uygular
//   resolve():              her iterasyonda: hızları düzeltir (esneklik + Coulomb sürtünmesi)
//   positionalCorrection(): iç içe geçmeyi kütleleriyle ters orantılı olarak giderir
class ImpulseSolver {
public:
    struct Settings {
        int iterations{10};                            // her adımda tüm temaslar kaç kez çözülür
        float correctionPercent{0.4f};                 // derinliğin her adımda düzeltilen oranı
        float penetrationSlop{0.01f};                  // bu kadar iç içe geçmeye izin ver (titreşimi önler)
        float restitutionThreshold{1.0f};              // bu hızın (m/s) altındaki çarpmalar sekmez
        bool warmStarting{true};                       // önceki adımın itmeleriyle başla
    };

    ImpulseSolver() = default;
    explicit ImpulseSolver(const Settings& s);

    void prepare(Contact& c) const;
    void warmStart(Contact& c) const;
    void resolve(Contact& c) const;
    void solve(Contact& c) const;                      // tek temas: prepare + warmStart + iterations × resolve
    void positionalCorrection(Contact& c) const;

    const Settings& settings() const noexcept { return settings_; }
    void setSettings(const Settings& s);

private:
    Settings settings_;
};

} // namespace aether
