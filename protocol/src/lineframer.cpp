#include "lineframer.h"

namespace mse::protocol
{
    LineFramer::LineFramer(uint64_t maxLineBytes)
        : mMaxLineBytes(maxLineBytes)
    {
    }

    void LineFramer::Feed(std::string_view bytes)
    {
        if(mFinished)
        {
            return;
        }
        if(mStart > 0)
        {
            //what was returned goes; the rest moves to the front
            mBuffer.erase(0, mStart);
            mScanned -= mStart;
            mStart = 0;
        }
        mBuffer.append(bytes);
    }

    void LineFramer::Finish()
    {
        mFinished = true;
    }

    bool LineFramer::Next(std::string& line, bool& tooLong)
    {
        line.clear();
        tooLong = false;
        while(true)
        {
            const uint64_t end = mBuffer.find('\n', mScanned);
            if(end == std::string::npos)
            {
                mScanned = mBuffer.size();
                if(mBuffer.size() - mStart > mMaxLineBytes)
                {
                    //longer than a line may be, and its end is not here yet: drop what there is of it
                    mDropping = true;
                    mBuffer.erase(mStart);
                    mScanned = mStart;
                }
                if(!mFinished)
                {
                    return false;
                }
                //the input has ended: what is left is the last line
                const bool dropped = mDropping;
                line = dropped ? std::string() : mBuffer.substr(mStart);
                const bool any = dropped || !line.empty();
                mBuffer.clear();
                mStart = 0;
                mScanned = 0;
                mDropping = false;
                if(!line.empty() && line.back() == '\r')
                {
                    line.pop_back();
                }
                tooLong = dropped;
                return any;
            }
            const uint64_t length = end - mStart;
            const bool dropped = mDropping || length > mMaxLineBytes;
            if(!dropped)
            {
                line.assign(mBuffer, mStart, length);
                if(!line.empty() && line.back() == '\r')
                {
                    line.pop_back();
                }
            }
            mStart = end + 1;
            mScanned = mStart;
            mDropping = false;
            if(mStart == mBuffer.size())
            {
                mBuffer.clear();
                mStart = 0;
                mScanned = 0;
            }
            tooLong = dropped;
            return true;
        }
    }

    uint64_t LineFramer::GetBufferedBytes() const
    {
        return mBuffer.size();
    }

    bool LineFramer::IsAtLineStart() const
    {
        return !mDropping && mBuffer.size() == mStart;
    }
}
