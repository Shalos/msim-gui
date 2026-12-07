#include "scriptcache.h"

#include <algorithm>

#include "mse/core/log.h"

namespace mse::editor
{
    namespace
    {
        // The time a file was last written; false (and the zero time) if there is no such file.
        bool readTime(const std::filesystem::path& file, std::filesystem::file_time_type& time)
        {
            std::error_code code;
            time = std::filesystem::last_write_time(file, code);
            if(code)
            {
                time = std::filesystem::file_time_type();
                return false;
            }
            return true;
        }
    }

    void ScriptCache::Check(Entry& entry)
    {
        ScriptInfo& info = entry.Info;
        //the time first: a file written while it is read is seen as changed by the next look
        entry.Found = readTime(mDirectory / info.Asset, entry.Time);
        entry.Stale = false;
        ++info.Checks;
        ScriptDescription description;
        ScriptError error;
        if(describeScript(info.Asset, mDirectory, ScriptLimits(), description, error, mFence))
        {
            info.Loaded = true;
            info.Described = true;
            info.Description = std::move(description);
            info.Error = ScriptError();
            info.ErrorLine.clear();
            return;
        }
        info.Loaded = false;
        info.Error = std::move(error);
        info.ErrorLine = formatScriptError(info.Error);
        //once per check, and a file is checked once per change
        logError("script", "{}{}", info.ErrorLine, info.Described ? " (the properties of the last version that loaded are kept)" : "");
    }

    const ScriptInfo& ScriptCache::Get(std::string_view asset, const std::filesystem::path& projectDirectory)
    {
        if(projectDirectory != mDirectory)
        {
            Clear();
            mDirectory = projectDirectory;
        }
        ++mUseCounter;
        auto found = std::find_if(mEntries.begin(), mEntries.end(), [asset](const Entry& entry)
                                  {
                                      return entry.Info.Asset == asset;
                                  });
        if(found == mEntries.end())
        {
            if(mEntries.size() >= MaxEntries)
            {
                //the entry asked for longest ago makes room
                mEntries.erase(std::min_element(mEntries.begin(), mEntries.end(), [](const Entry& a, const Entry& b)
                                                {
                                                    return a.Used < b.Used;
                                                }));
            }
            mEntries.emplace_back();
            found = mEntries.end() - 1;
            found->Info.Asset = std::string(asset);
        }
        found->Used = mUseCounter;
        if(found->Stale)
        {
            Check(*found);
        }
        return found->Info;
    }

    const ScriptInfo* ScriptCache::Find(std::string_view asset) const
    {
        for(const Entry& entry : mEntries)
        {
            if(entry.Info.Asset == asset)
            {
                return &entry.Info;
            }
        }
        return nullptr;
    }

    uint32_t ScriptCache::Invalidate(std::string_view asset)
    {
        uint32_t count = 0;
        for(Entry& entry : mEntries)
        {
            if(asset.empty() || entry.Info.Asset == asset)
            {
                entry.Stale = true;
                ++count;
            }
        }
        return count;
    }

    uint32_t ScriptCache::Refresh()
    {
        uint32_t count = 0;
        for(Entry& entry : mEntries)
        {
            if(entry.Stale)
            {
                Check(entry);
                ++count;
            }
        }
        return count;
    }

    void ScriptCache::CollectChanged(std::vector<std::string>& changed) const
    {
        for(const Entry& entry : mEntries)
        {
            std::filesystem::file_time_type time;
            const bool found = readTime(mDirectory / entry.Info.Asset, time);
            if(!entry.Stale && (found != entry.Found || (found && time != entry.Time)))
            {
                changed.push_back(entry.Info.Asset);
            }
        }
    }

    void ScriptCache::Clear()
    {
        mEntries.clear();
    }

    uint32_t ScriptCache::GetCount() const
    {
        return static_cast<uint32_t>(mEntries.size());
    }

    void ScriptCache::SetFence(const std::filesystem::path& fence)
    {
        if(fence != mFence)
        {
            mFence = fence;
            Clear();
        }
    }
}
