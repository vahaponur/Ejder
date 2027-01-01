#pragma once
// The clock for tests that judge the cost of code: the time the calling thread has computed, not
// the time that has passed. What else the machine is busy with must not decide whether a test passes.
#include <ctime>

inline double threadCpuSeconds() noexcept
{
    timespec now {};
    clock_gettime (CLOCK_THREAD_CPUTIME_ID, &now);
    return (double) now.tv_sec + 1.0e-9 * (double) now.tv_nsec;
}
