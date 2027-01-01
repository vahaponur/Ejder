#pragma once

// Tiny single-header test framework (no dependencies).
//
//   #include "tfw.h"
//   TEST_CASE ("biquad matches analog prototype") { CHECK_NEAR (a, b, 1e-6); }
//   TFW_MAIN()
//
// Each core/tests/test_*.cpp is built as its own executable and registered with ctest.
// Run a single case with:  ./test_xyz "substring of the case name"
// Checks are always active (they do not depend on NDEBUG).

#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <functional>
#include <string>
#include <vector>

namespace tfw
{
struct Case
{
    const char* name;
    std::function<void()> fn;
};

inline std::vector<Case>& registry()
{
    static std::vector<Case> r;
    return r;
}

struct Registrar
{
    Registrar (const char* name, std::function<void()> fn) { registry().push_back ({ name, std::move (fn) }); }
};

inline int& failureCount()
{
    static int f = 0;
    return f;
}

inline int& checkCount()
{
    static int c = 0;
    return c;
}

inline const char*& currentCase()
{
    static const char* c = "";
    return c;
}

inline void fail (const char* file, int line, const char* fmt, ...)
{
    ++failureCount();
    std::fprintf (stderr, "  FAIL [%s] %s:%d: ", currentCase(), file, line);
    va_list args;
    va_start (args, fmt);
    std::vfprintf (stderr, fmt, args);
    va_end (args);
    std::fprintf (stderr, "\n");
}

inline int runAll (int argc, char** argv)
{
    const char* filter = argc > 1 ? argv[1] : nullptr;
    int ran = 0;
    for (auto& c : registry())
    {
        if (filter != nullptr && std::strstr (c.name, filter) == nullptr)
            continue;
        currentCase() = c.name;
        const int before = failureCount();
        c.fn();
        ++ran;
        std::printf ("[%s] %s\n", failureCount() == before ? " ok " : "FAIL", c.name);
        std::fflush (stdout);
    }
    std::printf ("%d case(s), %d check(s), %d failure(s)\n", ran, checkCount(), failureCount());
    return failureCount() == 0 ? 0 : 1;
}
} // namespace tfw

#define TFW_CAT2(a, b) a##b
#define TFW_CAT(a, b) TFW_CAT2 (a, b)

#define TEST_CASE(name)                                                                       \
    static void TFW_CAT (tfw_case_fn_, __LINE__)();                                           \
    static tfw::Registrar TFW_CAT (tfw_case_reg_, __LINE__) (name, TFW_CAT (tfw_case_fn_, __LINE__)); \
    static void TFW_CAT (tfw_case_fn_, __LINE__)()

#define CHECK(cond)                                                          \
    do                                                                       \
    {                                                                        \
        ++tfw::checkCount();                                                 \
        if (! (cond))                                                        \
            tfw::fail (__FILE__, __LINE__, "CHECK(%s)", #cond);              \
    } while (false)

// printf-style message appended on failure
#define CHECK_MSG(cond, ...)                                                 \
    do                                                                       \
    {                                                                        \
        ++tfw::checkCount();                                                 \
        if (! (cond))                                                        \
            tfw::fail (__FILE__, __LINE__, __VA_ARGS__);                     \
    } while (false)

#define CHECK_NEAR(a, b, tol)                                                \
    do                                                                       \
    {                                                                        \
        ++tfw::checkCount();                                                 \
        const double tfw_a = (double) (a), tfw_b = (double) (b), tfw_t = (double) (tol); \
        if (! (std::abs (tfw_a - tfw_b) <= tfw_t))                           \
            tfw::fail (__FILE__, __LINE__, "CHECK_NEAR(%s, %s): %.12g vs %.12g (diff %.3g > tol %.3g)", \
                       #a, #b, tfw_a, tfw_b, std::abs (tfw_a - tfw_b), tfw_t); \
    } while (false)

#define TFW_MAIN() \
    int main (int argc, char** argv) { return tfw::runAll (argc, argv); }
