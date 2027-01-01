#pragma once
// What the tests need from the system, for macOS, Linux and Windows.
#include <cstddef>
#include <cstdint>
#include <cstdlib>

#if defined(_WIN32)
 #include <malloc.h>
#endif

#if ! defined(__has_feature)
 #define __has_feature(name) 0 // GCC
#endif

// libmalloc calls this hook, when it is set, for every allocation and release of the process, those
// inside system libraries included. Only macOS has it. Elsewhere it is an ordinary variable that
// nobody calls: the tests notice that, as they do under the sanitizers, and skip the count.
#if defined(__APPLE__)
extern "C" void (*malloc_logger) (uint32_t type, uintptr_t arg1, uintptr_t arg2, uintptr_t arg3, uintptr_t result, uint32_t framesToSkip);
constexpr bool kHasMallocHook = true;
#else
inline void (*malloc_logger) (uint32_t, uintptr_t, uintptr_t, uintptr_t, uintptr_t, uint32_t) = nullptr;
constexpr bool kHasMallocHook = false;
#endif

inline void* alignedAllocate (std::size_t alignment, std::size_t size) noexcept
{
    if (size == 0)
        size = 1;
#if defined(_WIN32)
    return _aligned_malloc (size, alignment);
#else
    void* p = nullptr;
    return posix_memalign (&p, alignment < sizeof (void*) ? sizeof (void*) : alignment, size) == 0 ? p : nullptr;
#endif
}

/** For memory from alignedAllocate() only. */
inline void alignedRelease (void* p) noexcept
{
#if defined(_WIN32)
    _aligned_free (p);
#else
    std::free (p);
#endif
}
