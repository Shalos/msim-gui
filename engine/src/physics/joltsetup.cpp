#include "joltsetup.h"

#include <cstdarg>
#include <cstdio>
#include <cstdlib>

#ifdef _WIN32
    #include <malloc.h>
#endif

#include <Jolt/Jolt.h>

#include <Jolt/Core/Factory.h>
#include <Jolt/RegisterTypes.h>

#include "mse/core/log.h"
#include "mse/physics/physicsworld.h"

namespace mse
{
    namespace
    {
        uint64_t allocationCount = 0;
        uint32_t assertCount = 0;
        uint32_t traceCount = 0;

        // Jolt's allocation functions: the C allocator with a count. Their signatures are Jolt's.
        void* joltAllocate(std::size_t size)
        {
            allocationCount++;
            return std::malloc(size);
        }

        void* joltReallocate(void* block, std::size_t, std::size_t newSize)
        {
            allocationCount++;
            return std::realloc(block, newSize);
        }

        void joltFree(void* block)
        {
            std::free(block);
        }

        void* joltAlignedAllocate(std::size_t size, std::size_t alignment)
        {
            allocationCount++;
#ifdef _WIN32
            return _aligned_malloc(size, alignment);
#else
            // aligned_alloc wants a size that is a multiple of the alignment.
            return std::aligned_alloc(alignment, (size + alignment - 1) / alignment * alignment);
#endif
        }

        void joltAlignedFree(void* block)
        {
#ifdef _WIN32
            _aligned_free(block);
#else
            std::free(block);
#endif
        }

        // Jolt traces when something is wrong inside it; the module is written so that it never does.
        void joltTrace(const char* format, ...)
        {
            char text[512];
            va_list arguments;
            va_start(arguments, format);
            std::vsnprintf(text, sizeof(text), format, arguments);
            va_end(arguments);
            traceCount++;
            logError("physics", "collision library: {}", text);
        }

#ifdef JPH_ENABLE_ASSERTS
        // Jolt's asserts (Debug builds). Returning false continues without a breakpoint.
        bool joltAssertFailed(const char* expression, const char* message, const char* file, JPH::uint line)
        {
            assertCount++;
            logError("physics", "collision library: assertion {} failed{}{} ({}:{})", expression, message != nullptr ? ": " : "", message != nullptr ? message : "", file, line);
            return false;
        }
#endif
    }

    void ensureJoltReady()
    {
        static bool ready = false;
        if(ready)
        {
            return;
        }
        ready = true;
        JPH::Allocate = joltAllocate;
        JPH::Reallocate = joltReallocate;
        JPH::Free = joltFree;
        JPH::AlignedAllocate = joltAlignedAllocate;
        JPH::AlignedFree = joltAlignedFree;
        JPH::Trace = joltTrace;
        JPH_IF_ENABLE_ASSERTS(JPH::AssertFailed = joltAssertFailed;)
        JPH::Factory::sInstance = new JPH::Factory();
        // Compares the definitions this file was compiled with against the library's and traces a difference.
        JPH::RegisterTypes();
    }

    uint64_t getPhysicsAllocationCount()
    {
        return allocationCount;
    }

    uint32_t getPhysicsAssertCount()
    {
        return assertCount;
    }

    uint32_t getPhysicsTraceCount()
    {
        return traceCount;
    }
}
