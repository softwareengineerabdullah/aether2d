#include "aether/core/Exceptions.hpp"

#include <sstream>

namespace aether {

namespace {
std::string buildMessage(const std::string& parameter, float value, const std::string& rule) {
    std::ostringstream os;
    os << "Gecersiz fizik parametresi: " << parameter << " = " << value << " (" << rule << ")";
    return os.str();
}
} // namespace

InvalidPhysicsParameterException::InvalidPhysicsParameterException(const std::string& parameter, float value,
                                                                   const std::string& rule)
    : std::invalid_argument(buildMessage(parameter, value, rule)), parameter_(parameter), value_(value) {}

InvalidPhysicsParameterException::InvalidPhysicsParameterException(const std::string& message)
    : std::invalid_argument(message) {}

} // namespace aether
