#pragma once

#include <cstdint>

namespace mse
{
    // Called when an MSE_ASSERT condition is false. The default handler logs the failure and aborts the process.
    // A handler that returns lets execution continue after the assert; tests use this to check that an assert fires.
    using AssertHandler = void (*)(const char* condition, const char* message, const char* file, int32_t line);

    // Sets the handler and returns the previous one. nullptr restores the default handler.
    AssertHandler setAssertHandler(AssertHandler handler);

    void reportAssertFailure(const char* condition, const char* message, const char* file, int32_t line);
}

// For programmer errors (broken preconditions and invariants), in every build type. Conditions that can fail at run
// time for outside reasons (files, devices, user input) are reported through return values and the log instead.
#define MSE_ASSERT(condition, message)                                         \
    do                                                                         \
    {                                                                          \
        const bool mseAssertCondition = static_cast<bool>(condition);          \
        if(!mseAssertCondition)                                                \
        {                                                                      \
            mse::reportAssertFailure(#condition, message, __FILE__, __LINE__); \
        }                                                                      \
    } while(false)
