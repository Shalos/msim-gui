#pragma once

#include <cstdint>
#include <filesystem>
#include <string>
#include <string_view>
#include <vector>

#include "mse/script/scriptcheck.h"
#include "mse/script/scripthost.h"

// What the script files that Script components name declare, kept by the session so that nothing runs a file per
// frame: the inspector shows a script's properties from here.
//
// Hot reload. A file is described (describeScript) when it is first asked for, and again after it was invalidated:
// by asset.reload, which the asset browser's watch asks for when the file's time changed. A file that fails then
// keeps the description of its last good check - the inspector goes on showing the properties, with the error
// line - and the error is logged once per change. A run is not touched by any of this: its Lua state keeps the
// code it loaded until the run starts again or is reset.
namespace mse::editor
{
    struct ScriptInfo
    {
        // Script.asset: the file's path relative to the project directory.
        std::string Asset;
        // The last check succeeded: Description is what the file declares now.
        bool Loaded = false;
        // Description holds the result of a check that succeeded (the last, or an earlier one).
        bool Described = false;
        ScriptDescription Description;
        // Why the last check failed (Kind NONE if it did not), and formatScriptError's line of it.
        ScriptError Error;
        std::string ErrorLine;
        // How often the file was checked.
        uint64_t Checks = 0;
    };

    class ScriptCache
    {
        public:
        // Most files kept; the one asked for longest ago is forgotten for another.
        static constexpr uint32_t MaxEntries = 256;

        // What the file declares; checked now if it was never asked for or was invalidated. Another project
        // directory than the last call's empties the cache first.
        const ScriptInfo& Get(std::string_view asset, const std::filesystem::path& projectDirectory);
        // The entry of a file if the cache has one; nullptr otherwise. Checks nothing.
        const ScriptInfo* Find(std::string_view asset) const;
        // Marks one file (if the cache has it), or all with an empty name, to be checked again. Returns how many.
        uint32_t Invalidate(std::string_view asset = {});
        // Checks every invalidated file now. Returns how many were checked.
        uint32_t Refresh();
        // The files whose time on disk is not the one of their last check (changed, deleted, appeared), appended
        // to `changed`. Looks at the file system: at most MaxEntries files.
        void CollectChanged(std::vector<std::string>& changed) const;
        void Clear();
        uint32_t GetCount() const;
        // A directory (links resolved) outside which no script file is read (the editor's --sandbox-dir); empty:
        // none. Changing it empties the cache.
        void SetFence(const std::filesystem::path& fence);

        private:
        struct Entry
        {
            ScriptInfo Info;
            bool Stale = true;
            bool Found = false;
            std::filesystem::file_time_type Time;
            uint64_t Used = 0;
        };

        void Check(Entry& entry);

        std::filesystem::path mDirectory;
        std::filesystem::path mFence;
        std::vector<Entry> mEntries;  // bounded by MaxEntries
        uint64_t mUseCounter = 0;
    };
}
