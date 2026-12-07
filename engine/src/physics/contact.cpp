#include "contact.h"

#include <algorithm>

namespace mse
{
    ContactLog::ContactLog(uint32_t capacity)
        : mCapacity(std::min(capacity, MaxContactEventLimit))
    {
    }

    void ContactLog::SetColliders(std::vector<ContactLogCollider> colliders)
    {
        mColliders = std::move(colliders);
    }

    std::span<const ContactLogCollider> ContactLog::GetColliders() const
    {
        return mColliders;
    }

    void ContactLog::Reserve(uint32_t count)
    {
        mEvents.reserve(std::min(count, mCapacity));
    }

    bool ContactLog::Append(const ContactEvent& event)
    {
        if(mEvents.size() >= mCapacity)
        {
            return false;
        }
        mEvents.push_back(event);
        return true;
    }

    std::span<const ContactEvent> ContactLog::GetEvents() const
    {
        return mEvents;
    }

    uint32_t ContactLog::GetCapacity() const
    {
        return mCapacity;
    }

    bool ContactLog::IsFull() const
    {
        return mEvents.size() >= mCapacity;
    }

    void ContactLog::Clear()
    {
        mEvents.clear();
    }
}
