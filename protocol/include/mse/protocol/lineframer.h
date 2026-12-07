#pragma once

#include <cstdint>
#include <string>
#include <string_view>

namespace mse::protocol
{
    // Cuts a stream of bytes into lines - the messages of the agent protocol, one per line - without ever holding
    // more than one line's limit plus what one Feed brought: a line longer than the limit is not stored; its bytes
    // are dropped as they arrive and it is reported as too long when its end comes.
    //
    // Use: Feed what a read returned, then call Next until it returns false; Finish when the input has ended, and
    // call Next once more for a last line without a line end. A line ends at '\n'; a '\r' before it is removed.
    class LineFramer
    {
        public:
        explicit LineFramer(uint64_t maxLineBytes);

        void Feed(std::string_view bytes);
        // The input has ended: what is left is a line (if it is not empty).
        void Finish();
        // The next complete line. `tooLong`: the line was longer than the limit and `line` is empty. Returns false
        // when no complete line is left.
        bool Next(std::string& line, bool& tooLong);
        // Bytes held: at most the limit plus the bytes of the Feed calls since the last Next that returned false.
        uint64_t GetBufferedBytes() const;
        // True if nothing of an unfinished line is held (the input may end here without losing anything).
        bool IsAtLineStart() const;

        private:
        uint64_t mMaxLineBytes;
        // What was fed and not yet returned; mStart is where the current line begins in it.
        std::string mBuffer;
        uint64_t mStart = 0;
        // Where the search for the line end continues.
        uint64_t mScanned = 0;
        // The current line is longer than the limit: its bytes are dropped until its end.
        bool mDropping = false;
        bool mFinished = false;
    };
}
