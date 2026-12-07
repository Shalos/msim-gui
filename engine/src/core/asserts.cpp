#include "asserts.h"

#include <atomic>
#include <cstdlib>

#include "mse/core/log.h"

namespace mse
{
    namespace
    {
        void defaultAssertHandler(const char* condition, const char* message, const char* file, int32_t line)
        {
            logError("assert", "{}:{}: assertion failed: {} ({})", file, line, condition, message);
            std::abort();
        }

        std::atomic<AssertHandler> Handler = &defaultAssertHandler;
    }

    AssertHandler setAssertHandler(AssertHandler handler)
    {
        return Handler.exchange(handler != nullptr ? handler : &defaultAssertHandler);
    }

    void reportAssertFailure(const char* condition, const char* message, const char* file, int32_t line)
    {
        Handler.load()(condition, message, file, line);
    }
}
