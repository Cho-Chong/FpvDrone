#pragma once

// Minimal dependency-free test framework (no network/FetchContent needed).
// Usage:  TEST(Suite, Name) { CHECK(x); CHECK_EQ(a, b); CHECK_NEAR(a, b, tol); }
// Run:    drone_tests [substring-filter]

#include <cmath>
#include <cstdio>
#include <sstream>
#include <string>
#include <type_traits>
#include <vector>

namespace TestFw
{

struct Case
{
    const char* suite;
    const char* name;
    void (*fn)();
};

inline std::vector<Case>& Registry()
{
    static std::vector<Case> r;
    return r;
}

struct Registrar
{
    Registrar(const char* s, const char* n, void (*f)()) { Registry().push_back({s, n, f}); }
};

inline int& CurrentFailures()
{
    static int f = 0;
    return f;
}

inline void Fail(const char* file, int line, const std::string& msg)
{
    ++CurrentFailures();
    std::printf("    FAIL %s:%d  %s\n", file, line, msg.c_str());
}

template <typename T>
std::string Str(const T& v)
{
    std::ostringstream ss;
    if constexpr (std::is_integral_v<T> && !std::is_same_v<T, bool>)
    {
        ss << static_cast<long long>(v);
    }
    else if constexpr (std::is_enum_v<T>)
    {
        ss << static_cast<long long>(v);
    }
    else
    {
        ss << v;
    }
    return ss.str();
}

} // namespace TestFw

#define TEST(suite, name)                                                                         \
    static void suite##_##name##_fn();                                                            \
    static TestFw::Registrar suite##_##name##_reg(#suite, #name, &suite##_##name##_fn);           \
    static void suite##_##name##_fn()

#define CHECK(cond)                                                                               \
    do {                                                                                          \
        if (!(cond)) { TestFw::Fail(__FILE__, __LINE__, "CHECK(" #cond ")"); }                    \
    } while (0)

#define CHECK_EQ(a, b)                                                                            \
    do {                                                                                          \
        const auto va_ = (a);                                                                     \
        const auto vb_ = (b);                                                                     \
        if (!(va_ == vb_)) {                                                                      \
            TestFw::Fail(__FILE__, __LINE__,                                                      \
                         std::string("CHECK_EQ(" #a ", " #b ")  got ") + TestFw::Str(va_) +       \
                             " vs " + TestFw::Str(vb_));                                          \
        }                                                                                         \
    } while (0)

#define CHECK_NEAR(a, b, tol)                                                                     \
    do {                                                                                          \
        const double va_ = static_cast<double>(a);                                                \
        const double vb_ = static_cast<double>(b);                                                \
        if (!(std::fabs(va_ - vb_) <= static_cast<double>(tol))) {                                \
            TestFw::Fail(__FILE__, __LINE__,                                                      \
                         std::string("CHECK_NEAR(" #a ", " #b ", " #tol ")  got ") +              \
                             TestFw::Str(va_) + " vs " + TestFw::Str(vb_));                       \
        }                                                                                         \
    } while (0)
