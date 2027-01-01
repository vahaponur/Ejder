#pragma once
// The clock for tests that judge the cost of code: the time the calling thread has computed, not
// the time that has passed. What else the machine is busy with must not decide whether a test passes.
#if defined(_WIN32)
 #ifndef NOMINMAX
  #define NOMINMAX
 #endif
 #include <windows.h>

inline double threadCpuSeconds() noexcept
{
    // Windows accounts thread time in steps of 15.6 ms, but counts its cycles exactly.
    static const double secondsPerCycle = []
    {
        LARGE_INTEGER frequency, start, now;
        QueryPerformanceFrequency (&frequency);
        QueryPerformanceCounter (&start);
        const unsigned long long cycles = __rdtsc();
        do
            QueryPerformanceCounter (&now);
        while (now.QuadPart - start.QuadPart < frequency.QuadPart / 20);
        return (double) (now.QuadPart - start.QuadPart) / (double) frequency.QuadPart / (double) (__rdtsc() - cycles);
    }();
    ULONG64 cycles = 0;
    QueryThreadCycleTime (GetCurrentThread(), &cycles);
    return (double) cycles * secondsPerCycle;
}
#else
 #include <ctime>

inline double threadCpuSeconds() noexcept
{
    timespec now {};
    clock_gettime (CLOCK_THREAD_CPUTIME_ID, &now);
    return (double) now.tv_sec + 1.0e-9 * (double) now.tv_nsec;
}
#endif

/** Limits are written for an Apple M-series processor. Other machines may take this much longer. */
#if defined(__APPLE__) && defined(__aarch64__)
constexpr double kMachineFactor = 1.0;
#else
constexpr double kMachineFactor = 4.0;
#endif
