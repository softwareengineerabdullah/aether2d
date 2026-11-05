#pragma once

// Bağımlılıksız, minimal birim test çatısı.
// TEST(grup, ad) ile tanımlanan her test kendini statik bir kayıt listesine ekler.

#include <cmath>
#include <functional>
#include <iostream>
#include <string>
#include <vector>

namespace testing {

struct TestCase {
    std::string group;
    std::string name;
    std::function<void()> body;
};

struct Registry {
    static std::vector<TestCase>& all() {
        static std::vector<TestCase> tests;
        return tests;
    }
};

struct Registrar {
    Registrar(const char* group, const char* name, std::function<void()> body) {
        Registry::all().push_back({group, name, std::move(body)});
    }
};

struct Failure {
    std::string message;
};

inline int& checkCount() {
    static int n = 0;
    return n;
}

} // namespace testing

#define TEST(group, name)                                                                       \
    static void test_##group##_##name();                                                        \
    static testing::Registrar registrar_##group##_##name(#group, #name, test_##group##_##name); \
    static void test_##group##_##name()

#define FAIL_AT(msg)                                                                            \
    throw testing::Failure{std::string(__FILE__) + ":" + std::to_string(__LINE__) + "  " + (msg)}

#define CHECK(cond)                                         \
    do {                                                    \
        ++testing::checkCount();                            \
        if (!(cond)) FAIL_AT("CHECK(" #cond ") basarisiz"); \
    } while (0)

#define CHECK_NEAR(actual, expected, tol)                                                           \
    do {                                                                                            \
        ++testing::checkCount();                                                                    \
        const double a_ = (actual), e_ = (expected);                                                \
        if (std::fabs(a_ - e_) > (tol))                                                             \
            FAIL_AT(std::string(#actual " = ") + std::to_string(a_) + ", beklenen " + std::to_string(e_)); \
    } while (0)

#define CHECK_THROWS(expr, ExceptionType)                                       \
    do {                                                                        \
        ++testing::checkCount();                                                \
        bool thrown_ = false;                                                   \
        try {                                                                   \
            (void)(expr);                                                       \
        } catch (const ExceptionType&) {                                        \
            thrown_ = true;                                                     \
        }                                                                       \
        if (!thrown_) FAIL_AT(#expr " beklenen istisnayi (" #ExceptionType ") firlatmadi"); \
    } while (0)
