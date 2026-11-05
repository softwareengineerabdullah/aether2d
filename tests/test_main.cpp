#include <cstring>

#include "TestFramework.hpp"

// Kullanım: aether_tests [grup]   (ör. aether_tests Vector2D)
int main(int argc, char** argv) {
    const char* filter = argc > 1 ? argv[1] : nullptr;
    int passed = 0;
    int failed = 0;
    std::string currentGroup;

    for (const auto& t : testing::Registry::all()) {
        if (filter && t.group != filter) continue;
        if (t.group != currentGroup) {
            currentGroup = t.group;
            std::cout << "\n[" << currentGroup << "]\n";
        }
        try {
            t.body();
            ++passed;
            std::cout << "  GECTI  " << t.name << '\n';
        } catch (const testing::Failure& f) {
            ++failed;
            std::cout << "  KALDI  " << t.name << "\n         " << f.message << '\n';
        } catch (const std::exception& e) {
            ++failed;
            std::cout << "  KALDI  " << t.name << "\n         beklenmeyen istisna: " << e.what() << '\n';
        }
    }

    std::cout << "\nSonuc: " << passed << " test gecti, " << failed << " test kaldi ("
              << testing::checkCount() << " dogrulama)\n";
    return failed == 0 ? 0 : 1;
}
