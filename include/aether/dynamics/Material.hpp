#pragma once

namespace aether {

// Yüzey malzemesi. Değerler setter'larda doğrulanır; geçersiz değer
// InvalidPhysicsParameterException fırlatır.
class Material {
public:
    Material() = default;
    Material(float restitution, float friction);

    float restitution() const noexcept { return restitution_; }
    float friction() const noexcept { return friction_; }

    void setRestitution(float e);                      // [0, 1]
    void setFriction(float mu);                        // >= 0

    // Hazır malzemeler
    static Material rubber() { return {0.8f, 0.9f}; }
    static Material wood() { return {0.3f, 0.5f}; }
    static Material steel() { return {0.1f, 0.4f}; }
    static Material ice() { return {0.05f, 0.02f}; }

private:
    float restitution_{0.2f};                          // esneklik katsayısı
    float friction_{0.5f};                             // sürtünme katsayısı
};

} // namespace aether
