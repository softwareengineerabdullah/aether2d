#pragma once

#include <stdexcept>
#include <string>

namespace aether {

// Geçersiz fizik parametresi (negatif kütle, [0,1] dışı esneklik, içbükey çokgen ...).
// std::invalid_argument'tan türetildiği için hem özel olarak hem de standart
// istisna olarak yakalanabilir.
class InvalidPhysicsParameterException : public std::invalid_argument {
public:
    InvalidPhysicsParameterException(const std::string& parameter, float value, const std::string& rule);
    explicit InvalidPhysicsParameterException(const std::string& message);

    const std::string& parameter() const noexcept { return parameter_; }
    float value() const noexcept { return value_; }

private:
    std::string parameter_;
    float value_{0.0f};
};

} // namespace aether
