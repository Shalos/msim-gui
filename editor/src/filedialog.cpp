#include "filedialog.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <system_error>
#include <unordered_map>

#ifdef _WIN32
    #ifndef WIN32_LEAN_AND_MEAN
        #define WIN32_LEAN_AND_MEAN
    #endif
    #ifndef NOMINMAX
        #define NOMINMAX
    #endif
    #ifndef NOGDI
        #define NOGDI
    #endif
    #include <windows.h>
    #undef ERROR
    #undef DELETE
#endif

#include "ui/icons.h"
#include "ui/theme.h"
#include "ui/widgets.h"

#include "mse/app/theme.h"
#include "mse/core/fileio.h"
#include "mse/core/json.h"

namespace mse::editor
{
    namespace
    {
        // Bounds on listed items, navigation history, places and examples (rule 9).
        constexpr uint32_t MaxListedEntries = 2000;
        constexpr uint32_t MaxBackHistory = 64;
        constexpr uint32_t MaxExamples = 256;
        constexpr uint32_t MaxExampleCategories = 64;
        constexpr uint32_t MaxExampleTags = 16;
        constexpr uint32_t MaxRecentPlaces = 4;
        constexpr uint32_t MaxAncestorWalk = 5;
        // Read only small model files when extracting example metadata (dimension, analysis).
        constexpr uint64_t MaxExampleMetaBytes = 2ull * 1024 * 1024;
        // Default and minimum modal sizes at UI scale 1.
        constexpr float DefaultDialogWidth = 860.0f;
        constexpr float DefaultDialogHeight = 560.0f;
        constexpr float MinDialogWidth = 480.0f;
        constexpr float MinDialogHeight = 320.0f;
        constexpr float SidebarWidth = 172.0f;
        constexpr float ExampleSidebarWidth = 182.0f;
        constexpr float ExampleDetailsHeight = 86.0f;
        constexpr float FilterWidth = 160.0f;
        constexpr float TypeComboWidth = 210.0f;

        std::string toLowerAscii(std::string_view text)
        {
            std::string out(text);
            for(char& c : out)
            {
                if(c >= 'A' && c <= 'Z')
                {
                    c = static_cast<char>(c - 'A' + 'a');
                }
            }
            return out;
        }

        bool containsCaseInsensitive(std::string_view haystack, std::string_view needle)
        {
            if(needle.empty())
            {
                return true;
            }
            const std::string lowerHaystack = toLowerAscii(haystack);
            const std::string lowerNeedle = toLowerAscii(needle);
            return lowerHaystack.find(lowerNeedle) != std::string::npos;
        }

        std::string formatFileSize(uint64_t bytes)
        {
            char buffer[32];
            if(bytes < 1024ull)
            {
                std::snprintf(buffer, sizeof(buffer), "%llu B", static_cast<unsigned long long>(bytes));
            }
            else if(bytes < 1024ull * 1024ull)
            {
                std::snprintf(buffer, sizeof(buffer), "%.1f KB", static_cast<double>(bytes) / 1024.0);
            }
            else if(bytes < 1024ull * 1024ull * 1024ull)
            {
                std::snprintf(buffer, sizeof(buffer), "%.1f MB", static_cast<double>(bytes) / (1024.0 * 1024.0));
            }
            else
            {
                std::snprintf(buffer, sizeof(buffer), "%.2f GB", static_cast<double>(bytes) / (1024.0 * 1024.0 * 1024.0));
            }
            return buffer;
        }

        const char* getWindowTitle(FileDialogPurpose purpose)
        {
            switch(purpose)
            {
            case FileDialogPurpose::OPEN:
                return "Open Model###Path";
            case FileDialogPurpose::SAVE_AS:
                return "Save Model As###Path";
            case FileDialogPurpose::COMPILE:
                return "Compile Model###Path";
            case FileDialogPurpose::SAVE_RESULTS:
                return "Save Results As###Path";
            case FileDialogPurpose::LOAD_RESULTS:
                return "Load Results###Path";
            case FileDialogPurpose::EXPORT_PATH:
                return "Select Export Output###Path";
            case FileDialogPurpose::NONE:
                break;
            }
            return "File###Path";
        }

        const char* getAcceptLabel(FileDialogPurpose purpose)
        {
            switch(purpose)
            {
            case FileDialogPurpose::OPEN:
            case FileDialogPurpose::LOAD_RESULTS:
                return "Open";
            case FileDialogPurpose::SAVE_AS:
            case FileDialogPurpose::SAVE_RESULTS:
                return "Save";
            case FileDialogPurpose::COMPILE:
                return "Compile";
            case FileDialogPurpose::EXPORT_PATH:
                return "Select";
            case FileDialogPurpose::NONE:
                break;
            }
            return "OK";
        }

        const char* getPrimaryFilterLabel(FileDialogPurpose purpose)
        {
            switch(purpose)
            {
            case FileDialogPurpose::OPEN:
                return "Models (*.msim, *.msimb)";
            case FileDialogPurpose::SAVE_AS:
                return "Model (*.msim)";
            case FileDialogPurpose::COMPILE:
                return "Compiled model (*.msimb)";
            case FileDialogPurpose::SAVE_RESULTS:
            case FileDialogPurpose::LOAD_RESULTS:
                return "Results (*.msimres)";
            case FileDialogPurpose::EXPORT_PATH:
                return "All files (*)";
            case FileDialogPurpose::NONE:
                break;
            }
            return "All files (*)";
        }

        const char* getDefaultExtension(FileDialogPurpose purpose)
        {
            switch(purpose)
            {
            case FileDialogPurpose::SAVE_AS:
                return ".msim";
            case FileDialogPurpose::COMPILE:
                return ".msimb";
            case FileDialogPurpose::SAVE_RESULTS:
                return ".msimres";
            case FileDialogPurpose::OPEN:
            case FileDialogPurpose::LOAD_RESULTS:
            case FileDialogPurpose::EXPORT_PATH:
            case FileDialogPurpose::NONE:
                break;
            }
            return "";
        }

        bool isSavePurpose(FileDialogPurpose purpose)
        {
            return purpose == FileDialogPurpose::SAVE_AS || purpose == FileDialogPurpose::COMPILE || purpose == FileDialogPurpose::SAVE_RESULTS || purpose == FileDialogPurpose::EXPORT_PATH;
        }

        std::string describeFileType(std::string_view extension)
        {
            if(extension == ".msim")
            {
                return "Model";
            }
            if(extension == ".msimb")
            {
                return "Compiled model";
            }
            if(extension == ".msimres")
            {
                return "Results";
            }
            if(extension == ".gltf" || extension == ".glb")
            {
                return "glTF 3D model";
            }
            if(extension == ".lua")
            {
                return "Lua script";
            }
            if(extension == ".msimpak")
            {
                return "Scene pack";
            }
            if(!extension.empty() && extension[0] == '.')
            {
                std::string upper(extension.substr(1));
                for(char& c : upper)
                {
                    if(c >= 'a' && c <= 'z')
                    {
                        c = static_cast<char>(c - 'a' + 'A');
                    }
                }
                return upper + " file";
            }
            return "File";
        }

        std::string friendlyExampleTitle(std::string_view stem)
        {
            if(stem == "cardan_shaft")
            {
                return "Cardan Shaft";
            }
            if(stem == "crankslider")
            {
                return "Crank-Slider";
            }
            if(stem == "crankslider_c7")
            {
                return "Crank-Slider (C7)";
            }
            if(stem == "doublepend")
            {
                return "Double Pendulum";
            }
            if(stem == "dynpend")
            {
                return "Dynamic Pendulum";
            }
            if(stem == "quarter_car")
            {
                return "Quarter Car Suspension";
            }
            if(stem == "spatial_pendulum")
            {
                return "Spatial Pendulum";
            }
            if(stem == "spatial_slidercrank")
            {
                return "Spatial Slider-Crank";
            }
            if(stem == "spring_pendulum2d")
            {
                return "2D Spring Pendulum";
            }
            std::string title;
            bool upperNext = true;
            for(const char c : stem)
            {
                if(c == '_' || c == '-')
                {
                    title.push_back(' ');
                    upperNext = true;
                }
                else
                {
                    if(upperNext && c >= 'a' && c <= 'z')
                    {
                        title.push_back(static_cast<char>(c - 'a' + 'A'));
                    }
                    else
                    {
                        title.push_back(c);
                    }
                    upperNext = false;
                }
            }
            return title;
        }

        std::string capitalizeWord(std::string_view word)
        {
            std::string out(word);
            if(!out.empty() && out[0] >= 'a' && out[0] <= 'z')
            {
                out[0] = static_cast<char>(out[0] - 'a' + 'A');
            }
            return out;
        }

        std::filesystem::path getSelfExecutableDirectory()
        {
#ifdef _WIN32
            std::wstring buffer(260, L'\0');
            for(uint32_t attempt = 0; attempt < 8; ++attempt)
            {
                const DWORD length = GetModuleFileNameW(nullptr, buffer.data(), static_cast<DWORD>(buffer.size()));
                if(length == 0)
                {
                    return {};
                }
                if(length < buffer.size())
                {
                    buffer.resize(length);
                    return std::filesystem::path(buffer).parent_path();
                }
                buffer.resize(buffer.size() * 2, L'\0');
            }
            return {};
#else
            std::error_code code;
            const std::filesystem::path exe = std::filesystem::read_symlink("/proc/self/exe", code);
            return code ? std::filesystem::path() : exe.parent_path();
#endif
        }

        std::filesystem::path getHomeDirectory()
        {
#ifdef _WIN32
            if(const char* profile = std::getenv("USERPROFILE"); profile != nullptr && profile[0] != '\0')
            {
                return std::filesystem::path(profile);
            }
            const char* drive = std::getenv("HOMEDRIVE");
            const char* path = std::getenv("HOMEPATH");
            if(drive != nullptr && path != nullptr && drive[0] != '\0' && path[0] != '\0')
            {
                return std::filesystem::path(std::string(drive) + std::string(path));
            }
#else
            if(const char* home = std::getenv("HOME"); home != nullptr && home[0] != '\0')
            {
                return std::filesystem::path(home);
            }
#endif
            return {};
        }

        bool isExcludedExampleSubdir(std::string_view name)
        {
            const std::string lower = toLowerAscii(name);
            return lower == "meshes" || lower == "scripts";
        }

        struct CatalogExampleMeta
        {
            std::string Title;
            std::string Summary;
            std::vector<std::string> Tags;
        };

        bool directoryHasExamples(const std::filesystem::path& directory)
        {
            std::error_code code;
            if(!std::filesystem::is_directory(directory, code))
            {
                return false;
            }
            for(std::filesystem::directory_iterator it(directory, std::filesystem::directory_options::skip_permission_denied, code), end; !code && it != end; it.increment(code))
            {
                std::error_code entryCode;
                if(it->is_regular_file(entryCode) && !entryCode)
                {
                    if(toLowerAscii(it->path().extension().string()) == ".msim")
                    {
                        return true;
                    }
                }
                else if(it->is_directory(entryCode) && !entryCode)
                {
                    const std::string folderName = it->path().filename().string();
                    if(folderName.empty() || folderName[0] == '.' || isExcludedExampleSubdir(folderName))
                    {
                        continue;
                    }
                    std::error_code subCode;
                    for(std::filesystem::directory_iterator subIt(it->path(), std::filesystem::directory_options::skip_permission_denied, subCode), subEnd; !subCode && subIt != subEnd; subIt.increment(subCode))
                    {
                        std::error_code subEntryCode;
                        if(subIt->is_regular_file(subEntryCode) && !subEntryCode && toLowerAscii(subIt->path().extension().string()) == ".msim")
                        {
                            return true;
                        }
                    }
                }
            }
            return false;
        }

        std::filesystem::path normalizeDir(const std::filesystem::path& path)
        {
            std::error_code code;
            std::filesystem::path resolved = std::filesystem::weakly_canonical(path, code);
            if(code || resolved.empty())
            {
                code.clear();
                resolved = std::filesystem::absolute(path, code);
            }
            return (code || resolved.empty()) ? path.lexically_normal() : resolved;
        }

        // Splits a directory path into cumulative breadcrumb segments (e.g. ["C:\", "dev", "msim"] or ["/", "home", "user"]).
        struct Breadcrumb
        {
            std::string Label;
            std::filesystem::path Path;
        };

        std::vector<Breadcrumb> buildBreadcrumbs(const std::filesystem::path& directory)
        {
            std::vector<Breadcrumb> crumbs;
            std::filesystem::path current;
            for(const std::filesystem::path& part : directory)
            {
                const std::string text = part.string();
                if(text.empty() || text == ".")
                {
                    continue;
                }
                if((text == "\\" || text == "/") && !crumbs.empty())
                {
                    // Merge Windows root slash with the drive letter ("C:" + "\" -> "C:\").
                    current /= part;
                    crumbs.back().Path = current;
                    crumbs.back().Label += text;
                    continue;
                }
                current /= part;
                crumbs.push_back({text, current});
            }
            return crumbs;
        }
    }

    std::filesystem::path findExamplesDirectory()
    {
        std::error_code code;
        const std::filesystem::path cwd = std::filesystem::current_path(code);
        if(!code && !cwd.empty())
        {
            for(const std::filesystem::path& candidate : {cwd / "assets" / "examples", cwd / "examples"})
            {
                if(directoryHasExamples(candidate))
                {
                    return normalizeDir(candidate);
                }
            }
        }
        std::filesystem::path ancestor = getSelfExecutableDirectory();
        for(uint32_t depth = 0; !ancestor.empty() && depth <= MaxAncestorWalk; ++depth)
        {
            for(const std::filesystem::path& candidate : {ancestor / "assets" / "examples", ancestor / "examples", ancestor / "share" / "msim-editor" / "examples"})
            {
                if(directoryHasExamples(candidate))
                {
                    return normalizeDir(candidate);
                }
            }
            const std::filesystem::path parent = ancestor.parent_path();
            if(parent == ancestor)
            {
                break;
            }
            ancestor = parent;
        }
        return {};
    }

    void FileDialog::Open(FileDialogPurpose purpose, const std::filesystem::path& documentPath, const std::vector<std::string>& recentFiles, bool examplesTab)
    {
        mPurpose = purpose;
        mRequestOpen = true;
        mOpen = true;
        mExamplesTab = examplesTab && purpose == FileDialogPurpose::OPEN;
        mSwitchToExamples = mExamplesTab;
        mSwitchToBrowse = !mExamplesTab;
        mFilterText.clear();
        mShowAllFiles = false;
        mEditingDir = false;
        mDirEditText.clear();
        mCreatingFolder = false;
        mNewFolderName.clear();
        mErrorText.clear();
        mBackHistory.clear();
        mSelectedExample = -1;
        mSelectedCategory = "all";
        mExampleFilter.clear();

        std::error_code code;
        mCwd = normalizeDir(std::filesystem::current_path(code));
        if(mCwd.empty())
        {
            mCwd = ".";
        }

        // Initial file name text matching the dialog's purpose.
        mFileName.clear();
        if(purpose == FileDialogPurpose::SAVE_AS && !documentPath.empty())
        {
            mFileName = documentPath.filename().string();
        }
        else if(purpose == FileDialogPurpose::COMPILE && !documentPath.empty())
        {
            mFileName = std::filesystem::path(documentPath.filename()).replace_extension(".msimb").string();
        }
        else if(purpose == FileDialogPurpose::SAVE_RESULTS && !documentPath.empty())
        {
            mFileName = std::filesystem::path(documentPath.filename()).replace_extension(".msimres").string();
        }

        // Start in the document's folder if it exists, otherwise the working directory.
        std::filesystem::path startDir = mCwd;
        if(!documentPath.empty())
        {
            const std::filesystem::path parent = documentPath.parent_path();
            if(!parent.empty())
            {
                const std::filesystem::path normalizedParent = normalizeDir(parent);
                if(std::filesystem::is_directory(normalizedParent, code))
                {
                    startDir = normalizedParent;
                }
            }
        }

        mExamplesDir = findExamplesDirectory();
        RefreshPlaces(documentPath, recentFiles);
        RefreshExamples();
        NavigateTo(startDir, false);
    }

    bool FileDialog::IsOpen() const
    {
        return mOpen;
    }

    void FileDialog::RefreshPlaces(const std::filesystem::path& documentPath, const std::vector<std::string>& recentFiles)
    {
        mPlaces.clear();
        std::error_code code;
        const auto addPlace = [this, &code](const std::string& id, const std::string& label, const std::filesystem::path& path, bool isExamples, bool isDrive)
        {
            if(path.empty())
            {
                return;
            }
            const std::filesystem::path resolved = isDrive ? path : normalizeDir(path);
            if(!std::filesystem::is_directory(resolved, code))
            {
                return;
            }
            for(const PlaceEntry& existing : mPlaces)
            {
                if(existing.IsExamples == isExamples && existing.IsDrive == isDrive && existing.Path == resolved)
                {
                    return;
                }
            }
            mPlaces.push_back({id, label, resolved, isExamples, isDrive});
        };

        if(!documentPath.empty() && !documentPath.parent_path().empty())
        {
            addPlace("dialog/place/project", "Project", documentPath.parent_path(), false, false);
        }
        addPlace("dialog/place/cwd", "Working Folder", mCwd, false, false);
        if(!mExamplesDir.empty())
        {
            addPlace("dialog/place/examples", "Examples", mExamplesDir, true, false);
        }

        const std::filesystem::path home = getHomeDirectory();
        if(!home.empty())
        {
            addPlace("dialog/place/home", "Home", home, false, false);
            addPlace("dialog/place/desktop", "Desktop", home / "Desktop", false, false);
            addPlace("dialog/place/documents", "Documents", home / "Documents", false, false);
        }

        // Unique parent folders from recent files (up to MaxRecentPlaces).
        uint32_t addedRecent = 0;
        for(const std::string& recent : recentFiles)
        {
            if(addedRecent >= MaxRecentPlaces)
            {
                break;
            }
            const std::filesystem::path parent = std::filesystem::path(recent).parent_path();
            if(parent.empty())
            {
                continue;
            }
            const std::filesystem::path normalized = normalizeDir(parent);
            if(!std::filesystem::is_directory(normalized, code))
            {
                continue;
            }
            bool duplicate = false;
            for(const PlaceEntry& existing : mPlaces)
            {
                if(existing.Path == normalized)
                {
                    duplicate = true;
                    break;
                }
            }
            if(!duplicate)
            {
                std::string label = normalized.filename().string();
                if(label.empty())
                {
                    label = normalized.string();
                }
                mPlaces.push_back({"dialog/place/recent_" + std::to_string(addedRecent), label, normalized, false, false});
                ++addedRecent;
            }
        }

#ifdef _WIN32
        const DWORD mask = GetLogicalDrives();
        for(uint32_t i = 0; i < 26; ++i)
        {
            if((mask & (1u << i)) == 0)
            {
                continue;
            }
            const char letter = static_cast<char>('A' + i);
            const std::string driveRoot = std::string(1, letter) + ":\\";
            const std::string label = std::string("Local Disk (") + letter + ":)";
            mPlaces.push_back({"dialog/place/drive_" + std::string(1, letter), label, std::filesystem::path(driveRoot), false, true});
        }
#else
        addPlace("dialog/place/root", "Root (/)", std::filesystem::path("/"), false, true);
#endif
    }

    void FileDialog::RefreshExamples()
    {
        mExamples.clear();
        mExampleCategories.clear();
        mSelectedExample = -1;
        if(mExamplesDir.empty())
        {
            return;
        }

        // Optional catalog.json manifest providing category order/descriptions and per-example titles/summaries/tags.
        std::vector<ExampleCategory> manifestCategories;
        std::unordered_map<std::string, uint64_t> manifestCategoryIndex;
        std::unordered_map<std::string, CatalogExampleMeta> catalogExamples;
        {
            std::error_code catalogCode;
            const std::filesystem::path catalogPath = mExamplesDir / "catalog.json";
            if(std::filesystem::is_regular_file(catalogPath, catalogCode) && !catalogCode)
            {
                const uint64_t catalogBytes = std::filesystem::file_size(catalogPath, catalogCode);
                if(!catalogCode && catalogBytes <= MaxExampleMetaBytes)
                {
                    if(const std::optional<std::string> text = readTextFile(catalogPath))
                    {
                        std::string parseError;
                        if(const std::optional<Json> root = parseJson(*text, parseError); root.has_value() && root->is_object())
                        {
                            std::string format;
                            int64_t version = 0;
                            const Json* formatNode = jsonFind(*root, "format");
                            const Json* versionNode = jsonFind(*root, "version");
                            if(formatNode != nullptr && jsonToString(*formatNode, format) && format == "msim-examples" &&
                               versionNode != nullptr && jsonToInt(*versionNode, version) && version == 1)
                            {
                                if(const Json* categoriesNode = jsonFind(*root, "categories"); categoriesNode != nullptr && categoriesNode->is_array())
                                {
                                    for(const Json& item : *categoriesNode)
                                    {
                                        if(!item.is_object() || manifestCategories.size() >= MaxExampleCategories)
                                        {
                                            continue;
                                        }
                                        std::string id;
                                        if(const Json* member = jsonFind(item, "id"); member == nullptr || !jsonToString(*member, id))
                                        {
                                            continue;
                                        }
                                        if(id == "all" || manifestCategoryIndex.count(id) > 0)
                                        {
                                            continue;
                                        }
                                        ExampleCategory cat;
                                        cat.Id = id;
                                        if(const Json* member = jsonFind(item, "title"); member != nullptr)
                                        {
                                            jsonToString(*member, cat.Title);
                                        }
                                        if(cat.Title.empty())
                                        {
                                            cat.Title = id.empty() ? std::string("General") : friendlyExampleTitle(id);
                                        }
                                        if(const Json* member = jsonFind(item, "description"); member != nullptr)
                                        {
                                            jsonToString(*member, cat.Description);
                                        }
                                        manifestCategoryIndex[cat.Id] = manifestCategories.size();
                                        manifestCategories.push_back(std::move(cat));
                                    }
                                }
                                if(const Json* examplesNode = jsonFind(*root, "examples"); examplesNode != nullptr && examplesNode->is_object())
                                {
                                    for(auto it = examplesNode->begin(); it != examplesNode->end(); ++it)
                                    {
                                        if(!it.value().is_object())
                                        {
                                            continue;
                                        }
                                        CatalogExampleMeta meta;
                                        if(const Json* member = jsonFind(it.value(), "title"); member != nullptr)
                                        {
                                            jsonToString(*member, meta.Title);
                                        }
                                        if(const Json* member = jsonFind(it.value(), "summary"); member != nullptr)
                                        {
                                            jsonToString(*member, meta.Summary);
                                        }
                                        if(const Json* tagsNode = jsonFind(it.value(), "tags"); tagsNode != nullptr && tagsNode->is_array())
                                        {
                                            for(const Json& tagValue : *tagsNode)
                                            {
                                                if(meta.Tags.size() >= MaxExampleTags)
                                                {
                                                    break;
                                                }
                                                std::string tag;
                                                if(jsonToString(tagValue, tag) && !tag.empty())
                                                {
                                                    meta.Tags.push_back(std::move(tag));
                                                }
                                            }
                                        }
                                        catalogExamples[it.key()] = std::move(meta);
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }

        const auto addExampleFile = [this, &catalogExamples](const std::filesystem::path& path, const std::string& categoryId, const std::string& relativePath, uint64_t fileBytes, bool haveSize)
        {
            if(mExamples.size() >= MaxExamples)
            {
                return;
            }
            ExampleEntry entry;
            entry.RelativePath = relativePath;
            entry.CategoryId = categoryId;
            entry.FileName = path.filename().string();
            entry.Title = friendlyExampleTitle(path.stem().string());
            entry.FullPath = normalizeDir(path);

            if(const auto metaIt = catalogExamples.find(relativePath); metaIt != catalogExamples.end())
            {
                if(!metaIt->second.Title.empty())
                {
                    entry.Title = metaIt->second.Title;
                }
                entry.Summary = metaIt->second.Summary;
                entry.Tags = metaIt->second.Tags;
            }

            // Read model dimension and analysis from the JSON header when small enough.
            if(haveSize && fileBytes <= MaxExampleMetaBytes)
            {
                if(const std::optional<std::string> text = readTextFile(path))
                {
                    std::string parseError;
                    if(const std::optional<Json> root = parseJson(*text, parseError); root.has_value() && root->is_object())
                    {
                        if(const Json* settings = jsonFind(*root, "settings"); settings != nullptr && settings->is_object())
                        {
                            std::string dim;
                            std::string analysis;
                            if(const Json* member = jsonFind(*settings, "dimension"); member != nullptr && jsonToString(*member, dim))
                            {
                                entry.Dimension = capitalizeWord(dim);
                            }
                            if(const Json* member = jsonFind(*settings, "analysis"); member != nullptr && jsonToString(*member, analysis))
                            {
                                entry.Analysis = capitalizeWord(analysis);
                            }
                        }
                    }
                }
            }
            mExamples.push_back(std::move(entry));
        };

        // Scan top-level .msim files (category "") and 1-level-deep category subdirectories (skipping meshes/scripts).
        std::error_code code;
        for(std::filesystem::directory_iterator it(mExamplesDir, std::filesystem::directory_options::skip_permission_denied, code), end; !code && it != end && mExamples.size() < MaxExamples; it.increment(code))
        {
            std::error_code entryCode;
            if(it->is_regular_file(entryCode) && !entryCode)
            {
                const std::filesystem::path path = it->path();
                if(toLowerAscii(path.extension().string()) != ".msim")
                {
                    continue;
                }
                std::error_code sizeCode;
                const uint64_t bytes = it->file_size(sizeCode);
                addExampleFile(path, "", path.filename().string(), bytes, !sizeCode);
            }
            else if(it->is_directory(entryCode) && !entryCode)
            {
                const std::filesystem::path subDir = it->path();
                const std::string folderName = subDir.filename().string();
                if(folderName.empty() || folderName[0] == '.' || isExcludedExampleSubdir(folderName))
                {
                    continue;
                }
                std::error_code subCode;
                for(std::filesystem::directory_iterator subIt(subDir, std::filesystem::directory_options::skip_permission_denied, subCode), subEnd; !subCode && subIt != subEnd && mExamples.size() < MaxExamples; subIt.increment(subCode))
                {
                    std::error_code subEntryCode;
                    if(!subIt->is_regular_file(subEntryCode) || subEntryCode)
                    {
                        continue;
                    }
                    const std::filesystem::path subPath = subIt->path();
                    if(toLowerAscii(subPath.extension().string()) != ".msim")
                    {
                        continue;
                    }
                    std::error_code sizeCode;
                    const uint64_t bytes = subIt->file_size(sizeCode);
                    const std::string relPath = folderName + "/" + subPath.filename().string();
                    addExampleFile(subPath, folderName, relPath, bytes, !sizeCode);
                }
            }
        }

        // Count discovered examples per category.
        std::unordered_map<std::string, uint32_t> counts;
        for(const ExampleEntry& example : mExamples)
        {
            ++counts[example.CategoryId];
        }

        // Build ordered category list: entry 0 = "all", then non-empty manifest categories, then unlisted discovered categories.
        mExampleCategories.push_back({"all", "All Examples", "Built-in multibody simulation models ready to open and run.", static_cast<uint32_t>(mExamples.size())});
        for(const ExampleCategory& cat : manifestCategories)
        {
            const auto countIt = counts.find(cat.Id);
            if(countIt != counts.end() && countIt->second > 0)
            {
                ExampleCategory copy = cat;
                copy.Count = countIt->second;
                mExampleCategories.push_back(std::move(copy));
            }
        }

        std::vector<ExampleCategory> extraCategories;
        for(const auto& [catId, count] : counts)
        {
            if(count == 0 || manifestCategoryIndex.count(catId) > 0)
            {
                continue;
            }
            ExampleCategory extra;
            extra.Id = catId;
            extra.Title = catId.empty() ? std::string("General") : friendlyExampleTitle(catId);
            extra.Count = count;
            extraCategories.push_back(std::move(extra));
        }
        std::sort(extraCategories.begin(), extraCategories.end(), [](const ExampleCategory& a, const ExampleCategory& b)
                  {
                      const std::string la = toLowerAscii(a.Title);
                      const std::string lb = toLowerAscii(b.Title);
                      if(la != lb)
                      {
                          return la < lb;
                      }
                      return a.Id < b.Id;
                  });
        for(ExampleCategory& extra : extraCategories)
        {
            if(mExampleCategories.size() >= MaxExampleCategories + 1)
            {
                break;
            }
            mExampleCategories.push_back(std::move(extra));
        }

        // Resolve each example's display category title and category ordering index.
        std::unordered_map<std::string, uint64_t> categoryOrder;
        for(uint64_t i = 1; i < mExampleCategories.size(); ++i)
        {
            categoryOrder[mExampleCategories[i].Id] = i;
        }
        for(ExampleEntry& example : mExamples)
        {
            const auto orderIt = categoryOrder.find(example.CategoryId);
            if(orderIt != categoryOrder.end())
            {
                example.CategoryTitle = mExampleCategories[orderIt->second].Title;
            }
            else
            {
                example.CategoryTitle = example.CategoryId.empty() ? std::string("General") : friendlyExampleTitle(example.CategoryId);
            }
        }

        // Sort examples by category order, then by Title within each category.
        std::sort(mExamples.begin(), mExamples.end(), [&categoryOrder](const ExampleEntry& a, const ExampleEntry& b)
                  {
                      const auto itA = categoryOrder.find(a.CategoryId);
                      const auto itB = categoryOrder.find(b.CategoryId);
                      const uint64_t orderA = itA != categoryOrder.end() ? itA->second : UINT64_MAX;
                      const uint64_t orderB = itB != categoryOrder.end() ? itB->second : UINT64_MAX;
                      if(orderA != orderB)
                      {
                          return orderA < orderB;
                      }
                      const std::string ta = toLowerAscii(a.Title);
                      const std::string tb = toLowerAscii(b.Title);
                      if(ta != tb)
                      {
                          return ta < tb;
                      }
                      if(a.Title != b.Title)
                      {
                          return a.Title < b.Title;
                      }
                      return a.RelativePath < b.RelativePath;
                  });

        // Ensure the active category still exists; fall back to "all".
        bool categoryFound = false;
        for(const ExampleCategory& cat : mExampleCategories)
        {
            if(cat.Id == mSelectedCategory)
            {
                categoryFound = true;
                break;
            }
        }
        if(!categoryFound)
        {
            mSelectedCategory = "all";
        }
    }

    void FileDialog::NavigateTo(const std::filesystem::path& directory, bool recordHistory)
    {
        std::error_code code;
        const std::filesystem::path target = normalizeDir(directory);
        if(!std::filesystem::is_directory(target, code))
        {
            mErrorText = "Folder does not exist: " + directory.string();
            return;
        }
        if(recordHistory && !mDirectory.empty() && mDirectory != target)
        {
            if(mBackHistory.size() >= MaxBackHistory)
            {
                mBackHistory.erase(mBackHistory.begin());
            }
            mBackHistory.push_back(mDirectory);
        }
        mDirectory = target;
        mEditingDir = false;
        mCreatingFolder = false;
        mErrorText.clear();
        RefreshEntries();
    }

    void FileDialog::NavigateUp()
    {
        const std::filesystem::path parent = mDirectory.parent_path();
        if(!parent.empty() && parent != mDirectory)
        {
            NavigateTo(parent);
        }
    }

    void FileDialog::NavigateBack()
    {
        if(mBackHistory.empty())
        {
            return;
        }
        const std::filesystem::path previous = mBackHistory.back();
        mBackHistory.pop_back();
        NavigateTo(previous, false);
    }

    bool FileDialog::MatchesFilter(const Entry& entry) const
    {
        if(!containsCaseInsensitive(entry.Name, mFilterText))
        {
            return false;
        }
        if(entry.IsDirectory || mShowAllFiles)
        {
            return true;
        }
        const bool results = mPurpose == FileDialogPurpose::SAVE_RESULTS || mPurpose == FileDialogPurpose::LOAD_RESULTS;
        if(results)
        {
            return entry.Extension == ".msimres";
        }
        if(mPurpose == FileDialogPurpose::SAVE_AS)
        {
            return entry.Extension == ".msim";
        }
        if(mPurpose == FileDialogPurpose::COMPILE)
        {
            return entry.Extension == ".msimb" || entry.Extension == ".msim";
        }
        return entry.Extension == ".msim" || entry.Extension == ".msimb";
    }

    void FileDialog::RefreshEntries()
    {
        mEntries.clear();
        mEntriesTruncated = false;
        std::error_code code;
        std::filesystem::directory_iterator iterator(mDirectory, std::filesystem::directory_options::skip_permission_denied, code);
        const std::filesystem::directory_iterator end;
        while(!code && iterator != end)
        {
            if(mEntries.size() >= MaxListedEntries)
            {
                mEntriesTruncated = true;
                break;
            }
            const std::filesystem::directory_entry& item = *iterator;
            std::error_code entryCode;
            const bool isDir = item.is_directory(entryCode);
            const bool isFile = !isDir && item.is_regular_file(entryCode);
            if(isDir || isFile)
            {
                Entry entry;
                entry.FullPath = item.path();
                entry.Name = entry.FullPath.filename().string();
                entry.IsDirectory = isDir;
                if(isDir)
                {
                    entry.TypeLabel = "Folder";
                }
                else
                {
                    entry.Extension = toLowerAscii(entry.FullPath.extension().string());
                    entry.TypeLabel = describeFileType(entry.Extension);
                    const uint64_t bytes = item.file_size(entryCode);
                    entry.SizeBytes = entryCode ? 0ull : bytes;
                }
                mEntries.push_back(std::move(entry));
            }
            iterator.increment(code);
        }
        SortEntries();
    }

    void FileDialog::SortEntries()
    {
        const SortColumn col = mSortColumn;
        const bool asc = mSortAscending;
        std::sort(mEntries.begin(), mEntries.end(), [col, asc](const Entry& a, const Entry& b)
                  {
                      // Folders always stay above files.
                      if(a.IsDirectory != b.IsDirectory)
                      {
                          return a.IsDirectory;
                      }
                      int32_t cmp = 0;
                      if(col == SortColumn::SIZE)
                      {
                          cmp = a.SizeBytes < b.SizeBytes ? -1 : (a.SizeBytes > b.SizeBytes ? 1 : 0);
                      }
                      else if(col == SortColumn::TYPE)
                      {
                          const std::string la = toLowerAscii(a.TypeLabel);
                          const std::string lb = toLowerAscii(b.TypeLabel);
                          cmp = la < lb ? -1 : (la > lb ? 1 : 0);
                      }
                      if(cmp == 0)
                      {
                          const std::string na = toLowerAscii(a.Name);
                          const std::string nb = toLowerAscii(b.Name);
                          cmp = na < nb ? -1 : (na > nb ? 1 : (a.Name < b.Name ? -1 : (a.Name > b.Name ? 1 : 0)));
                      }
                      return asc ? (cmp < 0) : (cmp > 0);
                  });
    }

    bool FileDialog::IsExampleVisible(int32_t index) const
    {
        if(index < 0 || static_cast<uint64_t>(index) >= mExamples.size())
        {
            return false;
        }
        const ExampleEntry& example = mExamples[static_cast<uint64_t>(index)];
        if(mSelectedCategory != "all" && example.CategoryId != mSelectedCategory)
        {
            return false;
        }
        if(mExampleFilter.empty())
        {
            return true;
        }
        if(containsCaseInsensitive(example.Title, mExampleFilter) ||
           containsCaseInsensitive(example.Summary, mExampleFilter) ||
           containsCaseInsensitive(example.CategoryTitle, mExampleFilter) ||
           containsCaseInsensitive(example.Dimension, mExampleFilter) ||
           containsCaseInsensitive(example.Analysis, mExampleFilter) ||
           containsCaseInsensitive(example.FileName, mExampleFilter))
        {
            return true;
        }
        for(const std::string& tag : example.Tags)
        {
            if(containsCaseInsensitive(tag, mExampleFilter))
            {
                return true;
            }
        }
        return false;
    }

    void FileDialog::EnsureSelectedExampleVisible()
    {
        if(mSelectedExample >= 0 && !IsExampleVisible(mSelectedExample))
        {
            mSelectedExample = -1;
        }
    }

    bool FileDialog::TryAccept(std::string& acceptedPath)
    {
        if(mExamplesTab && mPurpose == FileDialogPurpose::OPEN)
        {
            if(!IsExampleVisible(mSelectedExample))
            {
                return false;
            }
            acceptedPath = mExamples[static_cast<uint64_t>(mSelectedExample)].FullPath.generic_string();
            return true;
        }
        if(mFileName.empty())
        {
            return false;
        }
        std::filesystem::path typed(mFileName);
        std::error_code code;
        const std::filesystem::path candidate = typed.is_absolute() ? typed : (mDirectory / typed);
        // Typing an existing directory name navigates into it instead of trying to open a folder as a file.
        if(std::filesystem::is_directory(candidate, code))
        {
            NavigateTo(candidate);
            mFileName.clear();
            return false;
        }
        if(isSavePurpose(mPurpose) && typed.extension().empty())
        {
            typed += getDefaultExtension(mPurpose);
        }
        if(typed.is_absolute() || mDirectory == mCwd)
        {
            // Keep clean relative paths when browsing the working directory.
            acceptedPath = typed.lexically_normal().generic_string();
        }
        else
        {
            acceptedPath = (mDirectory / typed).lexically_normal().generic_string();
        }
        return true;
    }

    void FileDialog::DrawNavBar(UiContext& context)
    {
        const float scale = getThemeScale();
        const ThemeColors& colors = getThemeColors();
        const bool canUp = !mDirectory.empty() && mDirectory.parent_path() != mDirectory;

        if(ui::iconButton(context, "dialog/nav/back", ui::Icon::BACK, "Back", "Previous folder", {}, !mBackHistory.empty(), false, ui::ButtonSize::PANEL))
        {
            NavigateBack();
        }
        ImGui::SameLine(0.0f, 4.0f * scale);
        if(ui::iconButton(context, "dialog/nav/up", ui::Icon::FOLDER_OPEN, "Up", "Parent folder", "Backspace", canUp, false, ui::ButtonSize::PANEL))
        {
            NavigateUp();
        }
        ImGui::SameLine(0.0f, 4.0f * scale);
        if(ui::iconButton(context, "dialog/nav/refresh", ui::Icon::REFRESH, "Refresh", "Refresh folder contents", {}, true, false, ui::ButtonSize::PANEL))
        {
            RefreshEntries();
        }
        ImGui::SameLine(0.0f, 6.0f * scale);

        const float editBtnW = ui::getButtonSide(ui::ButtonSize::PANEL);
        const float filterW = FilterWidth * scale;
        const float spacing = ImGui::GetStyle().ItemSpacing.x;
        const float pathBarW = std::max(120.0f * scale, ImGui::GetContentRegionAvail().x - editBtnW - filterW - 2.0f * spacing);

        if(mEditingDir)
        {
            std::string committed;
            if(context.TextField("dialog/dir_input", "##dir_input", mDirEditText, committed, pathBarW))
            {
                mDirEditText = committed;
            }
            if(const char* live = context.GetLiveText("dialog/dir_input"))
            {
                mDirEditText = live;
            }
            if(context.WasSubmitted("dialog/dir_input"))
            {
                NavigateTo(std::filesystem::path(mDirEditText));
            }
        }
        else
        {
            const float barHeight = ui::getButtonSide(ui::ButtonSize::PANEL);
            ImGui::PushStyleColor(ImGuiCol_ChildBg, colors.BgField);
            ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(6.0f * scale, 2.0f * scale));
            if(ImGui::BeginChild("##breadcrumbs", ImVec2(pathBarW, barHeight), ImGuiChildFlags_Borders, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse))
            {
                const std::vector<Breadcrumb> crumbs = buildBreadcrumbs(mDirectory);
                // Show trailing breadcrumbs if the path is very deep so the current folder is always visible.
                uint64_t startIndex = 0;
                const float avail = ImGui::GetContentRegionAvail().x;
                float totalWidth = 0.0f;
                const float sepWidth = ImGui::CalcTextSize(" / ").x;
                for(uint64_t i = crumbs.size(); i > 0; --i)
                {
                    const float w = ImGui::CalcTextSize(crumbs[i - 1].Label.c_str()).x + 12.0f * scale + sepWidth;
                    if(totalWidth + w > avail && i < crumbs.size())
                    {
                        startIndex = i;
                        break;
                    }
                    totalWidth += w;
                }
                if(startIndex > 0)
                {
                    ImGui::PushStyleColor(ImGuiCol_Text, colors.TextSecondary);
                    ImGui::TextUnformatted("... >");
                    ImGui::PopStyleColor();
                    ImGui::SameLine(0.0f, 2.0f * scale);
                }
                ImGui::PushStyleColor(ImGuiCol_Button, IM_COL32(0, 0, 0, 0));
                ImGui::PushStyleColor(ImGuiCol_ButtonHovered, colors.BgHover);
                ImGui::PushStyleColor(ImGuiCol_ButtonActive, colors.BgPressed);
                ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(4.0f * scale, 1.0f * scale));
                for(uint64_t i = startIndex; i < crumbs.size(); ++i)
                {
                    if(i > startIndex)
                    {
                        ImGui::SameLine(0.0f, 1.0f * scale);
                        ImGui::PushStyleColor(ImGuiCol_Text, colors.TextDisabled);
                        ImGui::TextUnformatted(">");
                        ImGui::PopStyleColor();
                        ImGui::SameLine(0.0f, 1.0f * scale);
                    }
                    const bool isCurrent = (i + 1 == crumbs.size());
                    ImGui::PushID(static_cast<int32_t>(i));
                    ImGui::PushStyleColor(ImGuiCol_Text, isCurrent ? colors.TextPrimary : colors.TextSecondary);
                    const bool clicked = ImGui::SmallButton(crumbs[i].Label.c_str());
                    ImGui::PopStyleColor();
                    context.Item("dialog/crumb/" + std::to_string(i), crumbs[i].Label);
                    if(clicked && !isCurrent)
                    {
                        NavigateTo(crumbs[i].Path);
                    }
                    ImGui::PopID();
                }
                ImGui::PopStyleVar();
                ImGui::PopStyleColor(3);
            }
            ImGui::EndChild();
            ImGui::PopStyleVar();
            ImGui::PopStyleColor();
            context.Item("dialog/breadcrumbs", mDirectory.string());
            if(ImGui::IsItemHovered())
            {
                ImGui::SetTooltip("%s\nClick a folder segment to jump there, or click Edit path to type a path.", mDirectory.string().c_str());
            }
        }

        ImGui::SameLine(0.0f, 4.0f * scale);
        if(ui::iconButton(context, "dialog/nav/edit_dir", ui::Icon::RENAME, "Edit path", mEditingDir ? "Show breadcrumbs" : "Type or paste a folder path", {}, true, mEditingDir, ui::ButtonSize::PANEL))
        {
            mEditingDir = !mEditingDir;
            if(mEditingDir)
            {
                mDirEditText = mDirectory.string();
            }
        }

        ImGui::SameLine(0.0f, spacing);
        ui::searchField(context, "dialog/filter", mFilterText, "Filter...", filterW);
    }

    void FileDialog::DrawPlacesSidebar(UiContext& context, float width, float height)
    {
        const ThemeColors& colors = getThemeColors();
        const float scale = getThemeScale();
        ImGui::PushStyleColor(ImGuiCol_ChildBg, colors.BgApp);
        if(ImGui::BeginChild("##places", ImVec2(width, height), ImGuiChildFlags_Borders))
        {
            bool highlightedAny = false;
            const auto drawGroup = [&](const char* heading, bool drivesOnly)
            {
                bool any = false;
                for(const PlaceEntry& place : mPlaces)
                {
                    if(place.IsDrive == drivesOnly)
                    {
                        any = true;
                        break;
                    }
                }
                if(!any)
                {
                    return;
                }
                ImGui::PushStyleColor(ImGuiCol_Text, colors.TextDisabled);
                ImGui::TextUnformatted(heading);
                ImGui::PopStyleColor();
                for(uint64_t i = 0; i < mPlaces.size(); ++i)
                {
                    const PlaceEntry& place = mPlaces[i];
                    if(place.IsDrive != drivesOnly)
                    {
                        continue;
                    }
                    ImGui::PushID(static_cast<int32_t>(i));
                    const bool active = !highlightedAny && !mExamplesTab && place.Path == mDirectory;
                    if(active)
                    {
                        highlightedAny = true;
                    }
                    const ui::Icon icon = place.IsExamples ? ui::Icon::LAYERS : (active ? ui::Icon::FOLDER_OPEN : ui::Icon::FOLDER);
                    const std::string rowLabel = std::string(ui::getIconGlyph(icon)) + "  " + place.Label;
                    if(active)
                    {
                        ImGui::PushStyleColor(ImGuiCol_Header, colors.AccentSubtle);
                    }
                    const bool clicked = ImGui::Selectable(rowLabel.c_str(), active);
                    if(active)
                    {
                        ImGui::PopStyleColor();
                    }
                    context.Item(place.ItemId, place.Label);
                    if(ImGui::IsItemHovered(ImGuiHoveredFlags_DelayShort))
                    {
                        ImGui::SetTooltip("%s", place.Path.string().c_str());
                    }
                    if(clicked)
                    {
                        if(place.IsExamples && mPurpose == FileDialogPurpose::OPEN)
                        {
                            mSwitchToExamples = true;
                        }
                        else
                        {
                            NavigateTo(place.Path);
                        }
                    }
                    ImGui::PopID();
                }
                ImGui::Dummy(ImVec2(0.0f, 4.0f * scale));
            };

            drawGroup("PLACES", false);
#ifdef _WIN32
            drawGroup("DRIVES", true);
#else
            drawGroup("SYSTEM", true);
#endif
        }
        ImGui::EndChild();
        ImGui::PopStyleColor();
    }

    void FileDialog::DrawFileTable(UiContext& context, float height, bool& doubleClicked)
    {
        const ThemeColors& colors = getThemeColors();
        const ImGuiTableFlags tableFlags = ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersOuter | ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_Resizable | ImGuiTableFlags_Sortable | ImGuiTableFlags_ScrollY | ImGuiTableFlags_SizingStretchProp;
        if(!ImGui::BeginTable("##file_table", 3, tableFlags, ImVec2(0.0f, height)))
        {
            return;
        }
        ImGui::TableSetupScrollFreeze(0, 1);
        ImGui::TableSetupColumn("Name", ImGuiTableColumnFlags_DefaultSort, 4.2f, 0);
        ImGui::TableSetupColumn("Type", ImGuiTableColumnFlags_None, 1.5f, 1);
        ImGui::TableSetupColumn("Size", ImGuiTableColumnFlags_None, 1.1f, 2);
        ImGui::TableHeadersRow();

        if(ImGuiTableSortSpecs* specs = ImGui::TableGetSortSpecs(); specs != nullptr && specs->SpecsDirty)
        {
            if(specs->SpecsCount > 0)
            {
                const ImGuiTableColumnSortSpecs& spec = specs->Specs[0];
                mSortColumn = spec.ColumnUserID == 1 ? SortColumn::TYPE : (spec.ColumnUserID == 2 ? SortColumn::SIZE : SortColumn::NAME);
                mSortAscending = spec.SortDirection == ImGuiSortDirection_Ascending;
                SortEntries();
            }
            specs->SpecsDirty = false;
        }

        // Parent directory shortcut row ("..") when not at filesystem root.
        const bool canUp = !mDirectory.empty() && mDirectory.parent_path() != mDirectory;
        if(canUp && mFilterText.empty())
        {
            ImGui::TableNextRow();
            ImGui::TableNextColumn();
            const std::string upLabel = std::string(ui::getIconGlyph(ui::Icon::FOLDER)) + "  ..";
            ImGui::Selectable(upLabel.c_str(), false, ImGuiSelectableFlags_SpanAllColumns | ImGuiSelectableFlags_AllowDoubleClick);
            context.Item("dialog/dir/..", "..");
            if(ImGui::IsItemHovered() && ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left))
            {
                NavigateUp();
            }
            ImGui::TableNextColumn();
            ImGui::TextDisabled("Parent folder");
            ImGui::TableNextColumn();
        }

        std::filesystem::path navigateTarget;
        uint32_t visibleCount = 0;
        for(uint64_t i = 0; i < mEntries.size(); ++i)
        {
            const Entry& entry = mEntries[i];
            if(!MatchesFilter(entry))
            {
                continue;
            }
            ++visibleCount;
            ImGui::TableNextRow();
            ImGui::TableNextColumn();
            ImGui::PushID(static_cast<int32_t>(i));

            const bool selected = !entry.IsDirectory && entry.Name == mFileName;
            const ui::Icon glyph = entry.IsDirectory ? ui::Icon::FOLDER : (entry.Extension == ".msimres" ? ui::Icon::TABLE : ui::Icon::SCENE);
            const std::string rowText = std::string(ui::getIconGlyph(glyph)) + "  " + entry.Name;

            if(entry.IsDirectory)
            {
                ImGui::PushStyleColor(ImGuiCol_Text, colors.TextAccent);
            }
            const bool clicked = ImGui::Selectable(rowText.c_str(), selected, ImGuiSelectableFlags_SpanAllColumns | ImGuiSelectableFlags_AllowDoubleClick);
            if(entry.IsDirectory)
            {
                ImGui::PopStyleColor();
            }

            const std::string itemName = (entry.IsDirectory ? std::string("dialog/dir/") : std::string("dialog/file/")) + entry.Name;
            context.Item(itemName, entry.Name);

            if(clicked)
            {
                if(entry.IsDirectory)
                {
                    if(ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left))
                    {
                        navigateTarget = entry.FullPath;
                    }
                }
                else
                {
                    mFileName = entry.Name;
                    mErrorText.clear();
                    if(ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left))
                    {
                        doubleClicked = true;
                    }
                }
            }

            ImGui::TableNextColumn();
            ImGui::TextDisabled("%s", entry.TypeLabel.c_str());

            ImGui::TableNextColumn();
            if(!entry.IsDirectory)
            {
                const std::string sizeStr = formatFileSize(entry.SizeBytes);
                ImGui::TextDisabled("%s", sizeStr.c_str());
            }

            ImGui::PopID();
        }

        if(visibleCount == 0)
        {
            ImGui::TableNextRow();
            ImGui::TableNextColumn();
            ImGui::TextDisabled("%s", mFilterText.empty() ? "No matching files in this folder." : "No items match the current filter.");
        }
        ImGui::EndTable();

        if(!navigateTarget.empty())
        {
            NavigateTo(navigateTarget);
        }
    }

    void FileDialog::DrawBrowseTab(UiContext& context, bool& accepted, bool& doubleClicked)
    {
        const float scale = getThemeScale();
        const ThemeColors& colors = getThemeColors();
        DrawNavBar(context);
        ImGui::Dummy(ImVec2(0.0f, 2.0f * scale));

        // Reserve room at the bottom for optional notices, new folder input, filename + filter row, and action buttons.
        const float lineH = ImGui::GetFrameHeightWithSpacing();
        const float extraRows = (mPurpose == FileDialogPurpose::SAVE_AS ? 1.0f : 0.0f) + (!mErrorText.empty() ? 1.0f : 0.0f) + (mCreatingFolder ? 1.2f : 0.0f) + (mEntriesTruncated ? 0.9f : 0.0f);
        const float footerHeight = 2.35f * lineH + extraRows * ImGui::GetTextLineHeightWithSpacing() + 10.0f * scale;
        const float bodyHeight = std::max(120.0f * scale, ImGui::GetContentRegionAvail().y - footerHeight);

        const float sidebarW = std::min(SidebarWidth * scale, ImGui::GetContentRegionAvail().x * 0.34f);
        DrawPlacesSidebar(context, sidebarW, bodyHeight);
        ImGui::SameLine();
        DrawFileTable(context, bodyHeight, doubleClicked);

        if(mEntriesTruncated)
        {
            ImGui::TextDisabled("Showing the first %u entries in this folder.", MaxListedEntries);
        }
        if(mPurpose == FileDialogPurpose::SAVE_AS)
        {
            ImGui::TextDisabled("Saved into another directory, the model's references to assets are rewritten so that they still resolve.");
        }
        if(!mErrorText.empty())
        {
            ImGui::PushStyleColor(ImGuiCol_Text, colors.StatusError);
            ImGui::TextUnformatted(mErrorText.c_str());
            ImGui::PopStyleColor();
        }

        // Inline New Folder bar for save operations.
        if(mCreatingFolder)
        {
            ImGui::AlignTextToFramePadding();
            ImGui::TextUnformatted("New folder:");
            ImGui::SameLine();
            const float createButtonsW = 140.0f * scale;
            std::string typedFolder;
            if(context.TextField("dialog/new_folder_name", "##new_folder_name", mNewFolderName, typedFolder, std::max(100.0f * scale, ImGui::GetContentRegionAvail().x - createButtonsW)))
            {
                mNewFolderName = typedFolder;
            }
            if(const char* live = context.GetLiveText("dialog/new_folder_name"))
            {
                mNewFolderName = live;
            }
            ImGui::SameLine();
            const bool submitFolder = ui::button(context, "dialog/new_folder_create", "Create", ui::Icon::ADD, !mNewFolderName.empty()) || (context.WasSubmitted("dialog/new_folder_name") && !mNewFolderName.empty());
            ImGui::SameLine();
            const bool cancelFolder = ui::button(context, "dialog/new_folder_cancel", "Cancel");
            if(submitFolder)
            {
                std::error_code code;
                const std::filesystem::path created = mDirectory / mNewFolderName;
                if(std::filesystem::create_directory(created, code) && !code)
                {
                    mCreatingFolder = false;
                    mNewFolderName.clear();
                    NavigateTo(created);
                }
                else
                {
                    mErrorText = "Cannot create folder '" + mNewFolderName + "'" + (code ? ": " + code.message() : "");
                }
            }
            else if(cancelFolder)
            {
                mCreatingFolder = false;
                mNewFolderName.clear();
            }
        }

        // Filename input + extension filter dropdown.
        ImGui::AlignTextToFramePadding();
        ImGui::TextUnformatted("File name:");
        ImGui::SameLine();
        const float comboW = TypeComboWidth * scale;
        const float fieldW = std::max(120.0f * scale, ImGui::GetContentRegionAvail().x - comboW - ImGui::GetStyle().ItemSpacing.x);
        if(ImGui::IsWindowAppearing() && !mExamplesTab)
        {
            ImGui::SetKeyboardFocusHere();
        }
        std::string typed;
        if(context.TextField("dialog/path", "##path", mFileName, typed, fieldW))
        {
            mFileName = typed;
        }
        if(const char* live = context.GetLiveText("dialog/path"))
        {
            mFileName = live;
        }
        if(context.WasSubmitted("dialog/path") && !mFileName.empty())
        {
            accepted = true;
        }

        ImGui::SameLine();
        ImGui::SetNextItemWidth(comboW);
        const char* primaryFilter = getPrimaryFilterLabel(mPurpose);
        const char* preview = mShowAllFiles ? "All files (*)" : primaryFilter;
        if(ImGui::BeginCombo("##file_type_filter", preview))
        {
            if(ImGui::Selectable(primaryFilter, !mShowAllFiles))
            {
                mShowAllFiles = false;
            }
            if(ImGui::Selectable("All files (*)", mShowAllFiles))
            {
                mShowAllFiles = true;
            }
            ImGui::EndCombo();
        }
        context.Item("dialog/type_filter", preview);

        // Backspace goes up a folder when no text field is active.
        if(!ImGui::GetIO().WantTextInput && ImGui::IsKeyPressed(ImGuiKey_Backspace, false))
        {
            NavigateUp();
        }
    }

    void FileDialog::DrawExampleCategoriesSidebar(UiContext& context, float width, float height)
    {
        const float scale = getThemeScale();
        const ThemeColors& colors = getThemeColors();
        const ThemeSizes scaled = getScaledThemeSizes(scale);

        ImGui::PushStyleColor(ImGuiCol_ChildBg, colors.BgApp);
        if(ImGui::BeginChild("##example_categories", ImVec2(width, height), ImGuiChildFlags_Borders))
        {
            ImGui::PushStyleColor(ImGuiCol_Text, colors.TextDisabled);
            ImGui::TextUnformatted("CATEGORIES");
            ImGui::PopStyleColor();

            ImDrawList* draw = ImGui::GetWindowDrawList();
            ImFont* font = ImGui::GetFont();
            const float rowH = std::max(scaled.RowHeight, ImGui::GetTextLineHeight() + 6.0f * scale);

            for(uint64_t i = 0; i < mExampleCategories.size(); ++i)
            {
                if(i == 1)
                {
                    ImGui::Separator();
                    ImGui::Dummy(ImVec2(0.0f, 1.0f * scale));
                }
                const ExampleCategory& cat = mExampleCategories[i];
                const bool active = (mSelectedCategory == cat.Id);
                ImGui::PushID(static_cast<int32_t>(i));
                if(active)
                {
                    ImGui::PushStyleColor(ImGuiCol_Header, colors.AccentSubtle);
                }
                const bool clicked = ImGui::Selectable("##cat_row", active, ImGuiSelectableFlags_None, ImVec2(0.0f, rowH));
                if(active)
                {
                    ImGui::PopStyleColor();
                }

                const ImVec2 min = ImGui::GetItemRectMin();
                const ImVec2 max = ImGui::GetItemRectMax();
                const std::string itemId = "dialog/examples/category/" + (cat.Id.empty() ? std::string("general") : cat.Id);
                context.Item(itemId, cat.Title);

                if(!cat.Description.empty() && ImGui::IsItemHovered(ImGuiHoveredFlags_DelayShort))
                {
                    if(ImGui::BeginTooltip())
                    {
                        ImGui::PushTextWrapPos(ImGui::GetFontSize() * 24.0f);
                        ImGui::TextUnformatted(cat.Description.c_str());
                        ImGui::PopTextWrapPos();
                        ImGui::EndTooltip();
                    }
                }

                if(active)
                {
                    draw->AddRectFilled(min, ImVec2(min.x + 2.0f * scale, max.y), colors.Accent);
                }

                float x = min.x + 6.0f * scale;
                const ui::Icon icon = cat.Id == "all" ? ui::Icon::LAYERS : (active ? ui::Icon::FOLDER_OPEN : ui::Icon::FOLDER);
                ui::drawIcon(draw, icon, ImVec2(x, min.y), ImVec2(x + scaled.IconSmall, max.y), scaled.IconSmall, active ? colors.TextAccent : colors.TextSecondary);
                x += scaled.IconSmall + 6.0f * scale;

                // Right-aligned count badge.
                const std::string countStr = std::to_string(cat.Count);
                const ImVec2 countSize = font->CalcTextSizeA(scaled.FontSmall, FLT_MAX, 0.0f, countStr.c_str());
                const float pillPadX = 5.0f * scale;
                const float pillW = std::max(countSize.x + 2.0f * pillPadX, 18.0f * scale);
                const float pillH = std::min(rowH - 4.0f * scale, countSize.y + 4.0f * scale);
                const float pillRight = max.x - 4.0f * scale;
                const float pillLeft = pillRight - pillW;
                const float pillTop = std::floor(0.5f * (min.y + max.y - pillH));
                draw->AddRectFilled(ImVec2(pillLeft, pillTop), ImVec2(pillRight, pillTop + pillH), active ? colors.BgRaised : colors.BgPanel, 0.5f * pillH);
                draw->AddText(font, scaled.FontSmall, ImVec2(std::floor(pillLeft + 0.5f * (pillW - countSize.x)), std::floor(0.5f * (min.y + max.y - countSize.y))), active ? colors.TextAccent : colors.TextSecondary, countStr.c_str());

                // Category label clipped cleanly before the badge.
                const float textLimit = std::max(x, pillLeft - 4.0f * scale);
                const float textY = std::floor(0.5f * (min.y + max.y - ImGui::GetTextLineHeight()));
                draw->PushClipRect(ImVec2(x, min.y), ImVec2(textLimit, max.y), true);
                draw->AddText(ImVec2(x, textY), active ? colors.TextPrimary : colors.TextSecondary, cat.Title.c_str());
                draw->PopClipRect();

                if(clicked && mSelectedCategory != cat.Id)
                {
                    mSelectedCategory = cat.Id;
                    EnsureSelectedExampleVisible();
                }
                ImGui::PopID();
            }
        }
        ImGui::EndChild();
        ImGui::PopStyleColor();
    }

    void FileDialog::DrawExampleDetailsPanel(UiContext& context, float height)
    {
        const float scale = getThemeScale();
        const ThemeColors& colors = getThemeColors();
        const ThemeSizes scaled = getScaledThemeSizes(scale);

        std::string detailsText;
        ImGui::PushStyleColor(ImGuiCol_ChildBg, colors.BgApp);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(10.0f * scale, 6.0f * scale));
        if(ImGui::BeginChild("##example_details", ImVec2(0.0f, height), ImGuiChildFlags_Borders))
        {
            const float contentRight = ImGui::GetCursorScreenPos().x + ImGui::GetContentRegionAvail().x;
            ImFont* heading = ui::getHeadingFont();
            if(IsExampleVisible(mSelectedExample))
            {
                const ExampleEntry& ex = mExamples[static_cast<uint64_t>(mSelectedExample)];
                detailsText = ex.Title;
                if(!ex.Summary.empty())
                {
                    detailsText += ": " + ex.Summary;
                }

                if(heading != nullptr)
                {
                    ImGui::PushFont(heading, 0.0f);
                }
                ImGui::PushStyleColor(ImGuiCol_Text, colors.TextAccent);
                ImGui::TextUnformatted(ex.Title.c_str());
                ImGui::PopStyleColor();
                if(heading != nullptr)
                {
                    ImGui::PopFont();
                }

                std::string metaLine = ex.CategoryTitle;
                if(!ex.Dimension.empty())
                {
                    metaLine += "  |  " + ex.Dimension;
                }
                if(!ex.Analysis.empty())
                {
                    metaLine += "  |  " + ex.Analysis;
                }
                const float remainingOnTitleLine = contentRight - ImGui::GetItemRectMax().x - 10.0f * scale;
                if(remainingOnTitleLine >= ImGui::CalcTextSize(metaLine.c_str()).x)
                {
                    ImGui::SameLine(0.0f, 10.0f * scale);
                }
                ImGui::PushStyleColor(ImGuiCol_Text, colors.TextSecondary);
                ImGui::TextUnformatted(metaLine.c_str());
                ImGui::PopStyleColor();

                if(!ex.Summary.empty())
                {
                    ImGui::PushStyleColor(ImGuiCol_Text, colors.TextPrimary);
                    ImGui::PushTextWrapPos(0.0f);
                    ImGui::TextUnformatted(ex.Summary.c_str());
                    ImGui::PopTextWrapPos();
                    ImGui::PopStyleColor();
                }
                else
                {
                    ImGui::PushStyleColor(ImGuiCol_Text, colors.TextDisabled);
                    ImGui::TextUnformatted(ex.RelativePath.c_str());
                    ImGui::PopStyleColor();
                }

                if(!ex.Tags.empty())
                {
                    ImGui::Dummy(ImVec2(0.0f, 1.0f * scale));
                    ImDrawList* draw = ImGui::GetWindowDrawList();
                    ImFont* font = ImGui::GetFont();
                    const float tagPadX = 6.0f * scale;
                    const float tagGap = 4.0f * scale;
                    const float tagH = scaled.FontSmall + 4.0f * scale;
                    for(uint64_t t = 0; t < ex.Tags.size(); ++t)
                    {
                        const std::string& tag = ex.Tags[t];
                        const ImVec2 textSz = font->CalcTextSizeA(scaled.FontSmall, FLT_MAX, 0.0f, tag.c_str());
                        const float pillW = textSz.x + 2.0f * tagPadX;
                        if(t > 0)
                        {
                            const float nextX = ImGui::GetItemRectMax().x + tagGap;
                            if(nextX + pillW <= contentRight)
                            {
                                ImGui::SameLine(0.0f, tagGap);
                            }
                        }
                        const ImVec2 pos = ImGui::GetCursorScreenPos();
                        ImGui::Dummy(ImVec2(pillW, tagH));
                        draw->AddRectFilled(pos, ImVec2(pos.x + pillW, pos.y + tagH), colors.BgRaised, 0.5f * tagH);
                        draw->AddRect(pos, ImVec2(pos.x + pillW, pos.y + tagH), colors.BorderSubtle, 0.5f * tagH);
                        draw->AddText(font, scaled.FontSmall, ImVec2(pos.x + tagPadX, std::floor(pos.y + 0.5f * (tagH - textSz.y))), colors.TextSecondary, tag.c_str());
                    }
                }
            }
            else
            {
                const ExampleCategory* activeCat = nullptr;
                for(const ExampleCategory& cat : mExampleCategories)
                {
                    if(cat.Id == mSelectedCategory)
                    {
                        activeCat = &cat;
                        break;
                    }
                }
                const std::string catTitle = activeCat != nullptr ? activeCat->Title : std::string("Examples");
                const std::string catDesc = (activeCat != nullptr && !activeCat->Description.empty())
                                                ? activeCat->Description
                                                : std::string("Select an example from the list to inspect its details, or double-click to open it.");
                detailsText = catTitle + ": " + catDesc;

                if(heading != nullptr)
                {
                    ImGui::PushFont(heading, 0.0f);
                }
                ImGui::PushStyleColor(ImGuiCol_Text, colors.TextPrimary);
                ImGui::TextUnformatted(catTitle.c_str());
                ImGui::PopStyleColor();
                if(heading != nullptr)
                {
                    ImGui::PopFont();
                }
                if(activeCat != nullptr)
                {
                    ImGui::SameLine(0.0f, 8.0f * scale);
                    ImGui::TextDisabled("(%u %s)", activeCat->Count, activeCat->Count == 1 ? "model" : "models");
                }
                ImGui::PushStyleColor(ImGuiCol_Text, colors.TextSecondary);
                ImGui::PushTextWrapPos(0.0f);
                ImGui::TextUnformatted(catDesc.c_str());
                ImGui::PopTextWrapPos();
                ImGui::PopStyleColor();
            }
        }
        ImGui::EndChild();
        ImGui::PopStyleVar();
        ImGui::PopStyleColor();
        context.Item("dialog/examples/details", detailsText);
    }

    void FileDialog::DrawExamplesTab(UiContext& context, bool& accepted)
    {
        const float scale = getThemeScale();
        const ThemeColors& colors = getThemeColors();

        if(ui::searchField(context, "dialog/examples/filter", mExampleFilter, "Search examples...", -1.0f))
        {
            EnsureSelectedExampleVisible();
        }
        ImGui::Dummy(ImVec2(0.0f, 2.0f * scale));

        const float footerHeight = ImGui::GetFrameHeightWithSpacing() + 12.0f * scale;
        const float bodyHeight = std::max(160.0f * scale, ImGui::GetContentRegionAvail().y - footerHeight);

        if(mExamples.empty())
        {
            ImGui::BeginChild("##examples_empty", ImVec2(0.0f, bodyHeight), ImGuiChildFlags_Borders);
            ui::emptyState(context, "dialog/examples/empty", ui::Icon::LAYERS, "No example models found in assets/examples.");
            ImGui::EndChild();
            return;
        }

        EnsureSelectedExampleVisible();

        const float sidebarW = std::min(ExampleSidebarWidth * scale, ImGui::GetContentRegionAvail().x * 0.32f);
        DrawExampleCategoriesSidebar(context, sidebarW, bodyHeight);
        ImGui::SameLine();

        ImGui::BeginGroup();
        const float splitGap = ImGui::GetStyle().ItemSpacing.y;
        const float detailsHeight = std::min(ExampleDetailsHeight * scale, std::max(60.0f * scale, bodyHeight * 0.35f));
        const float tableHeight = std::max(80.0f * scale, bodyHeight - detailsHeight - splitGap);

        const bool showCategoryColumn = (mSelectedCategory == "all");
        const int32_t columnCount = showCategoryColumn ? 5 : 4;
        const char* tableId = showCategoryColumn ? "##examples_table_all" : "##examples_table_cat";
        const ImGuiTableFlags tableFlags = ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersOuter | ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_ScrollY | ImGuiTableFlags_SizingStretchProp;
        if(ImGui::BeginTable(tableId, columnCount, tableFlags, ImVec2(0.0f, tableHeight)))
        {
            ImGui::TableSetupScrollFreeze(0, 1);
            if(showCategoryColumn)
            {
                ImGui::TableSetupColumn("Example", ImGuiTableColumnFlags_None, 2.55f);
                ImGui::TableSetupColumn("Category", ImGuiTableColumnFlags_None, 1.45f);
                ImGui::TableSetupColumn("Dimension", ImGuiTableColumnFlags_None, 0.95f);
                ImGui::TableSetupColumn("Analysis", ImGuiTableColumnFlags_None, 1.05f);
                ImGui::TableSetupColumn("File", ImGuiTableColumnFlags_None, 2.15f);
            }
            else
            {
                ImGui::TableSetupColumn("Example", ImGuiTableColumnFlags_None, 3.0f);
                ImGui::TableSetupColumn("Dimension", ImGuiTableColumnFlags_None, 1.1f);
                ImGui::TableSetupColumn("Analysis", ImGuiTableColumnFlags_None, 1.2f);
                ImGui::TableSetupColumn("File", ImGuiTableColumnFlags_None, 2.0f);
            }
            ImGui::TableHeadersRow();

            uint32_t visibleCount = 0;
            for(uint64_t i = 0; i < mExamples.size(); ++i)
            {
                if(!IsExampleVisible(static_cast<int32_t>(i)))
                {
                    continue;
                }
                ++visibleCount;
                const ExampleEntry& example = mExamples[i];
                ImGui::TableNextRow();
                ImGui::TableNextColumn();
                ImGui::PushID(static_cast<int32_t>(i));

                const bool selected = (mSelectedExample == static_cast<int32_t>(i));
                const std::string label = std::string(ui::getIconGlyph(ui::Icon::SCENE)) + "  " + example.Title;
                if(selected)
                {
                    ImGui::PushStyleColor(ImGuiCol_Header, colors.AccentSubtle);
                }
                const bool clicked = ImGui::Selectable(label.c_str(), selected, ImGuiSelectableFlags_SpanAllColumns | ImGuiSelectableFlags_AllowDoubleClick);
                if(selected)
                {
                    ImGui::PopStyleColor();
                }
                context.Item("dialog/example/" + example.FileName, example.Title);
                if(clicked)
                {
                    mSelectedExample = static_cast<int32_t>(i);
                    if(ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left))
                    {
                        accepted = true;
                    }
                }

                if(showCategoryColumn)
                {
                    ImGui::TableNextColumn();
                    ImGui::TextDisabled("%s", example.CategoryTitle.c_str());
                }

                ImGui::TableNextColumn();
                ImGui::TextDisabled("%s", example.Dimension.empty() ? "-" : example.Dimension.c_str());

                ImGui::TableNextColumn();
                ImGui::TextDisabled("%s", example.Analysis.empty() ? "-" : example.Analysis.c_str());

                ImGui::TableNextColumn();
                ImGui::TextDisabled("%s", example.FileName.c_str());

                ImGui::PopID();
            }

            if(visibleCount == 0)
            {
                ImGui::TableNextRow();
                ImGui::TableNextColumn();
                ImGui::TextDisabled("%s", mExampleFilter.empty() ? "No examples in this category." : "No examples match the current search.");
            }
            ImGui::EndTable();
        }

        DrawExampleDetailsPanel(context, detailsHeight);
        ImGui::EndGroup();
    }

    FileDialogResult FileDialog::Draw(UiContext& context, const ImVec2& center)
    {
        FileDialogResult result;
        const char* title = getWindowTitle(mPurpose);
        if(mRequestOpen)
        {
            ImGui::OpenPopup(title);
            mRequestOpen = false;
        }
        if(!mOpen)
        {
            return result;
        }

        const float scale = getThemeScale();
        const ImGuiViewport* viewport = ImGui::GetMainViewport();
        const float maxW = std::max(MinDialogWidth, viewport->Size.x * 0.92f);
        const float maxH = std::max(MinDialogHeight, viewport->Size.y * 0.90f);
        const float initW = std::min(DefaultDialogWidth * scale, maxW);
        const float initH = std::min(DefaultDialogHeight * scale, maxH);
        ImGui::SetNextWindowPos(center, ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));
        ImGui::SetNextWindowSize(ImVec2(initW, initH), ImGuiCond_Appearing);
        ImGui::SetNextWindowSizeConstraints(ImVec2(std::min(MinDialogWidth * scale, maxW), std::min(MinDialogHeight * scale, maxH)), ImVec2(maxW, maxH));

        if(!ImGui::BeginPopupModal(title, nullptr, ImGuiWindowFlags_NoSavedSettings))
        {
            return result;
        }
        const ImVec2 position = ImGui::GetWindowPos();
        context.ItemRect("dialog/path_window", position, ImVec2(position.x + ImGui::GetWindowSize().x, position.y + ImGui::GetWindowSize().y), true, true);

        bool accepted = false;
        bool doubleClicked = false;

        if(mPurpose == FileDialogPurpose::OPEN)
        {
            if(ImGui::BeginTabBar("##open_dialog_tabs"))
            {
                const ImGuiTabItemFlags browseFlags = mSwitchToBrowse ? ImGuiTabItemFlags_SetSelected : ImGuiTabItemFlags_None;
                const bool browseOpen = ImGui::BeginTabItem("Browse", nullptr, browseFlags);
                context.Item("dialog/tab/browse", "Browse");
                if(browseOpen)
                {
                    mExamplesTab = false;
                    DrawBrowseTab(context, accepted, doubleClicked);
                    ImGui::EndTabItem();
                }

                const ImGuiTabItemFlags examplesFlags = mSwitchToExamples ? ImGuiTabItemFlags_SetSelected : ImGuiTabItemFlags_None;
                const bool examplesOpen = ImGui::BeginTabItem("Examples", nullptr, examplesFlags);
                context.Item("dialog/tab/examples", "Examples");
                if(examplesOpen)
                {
                    mExamplesTab = true;
                    DrawExamplesTab(context, accepted);
                    ImGui::EndTabItem();
                }
                mSwitchToBrowse = false;
                mSwitchToExamples = false;
                ImGui::EndTabBar();
            }
        }
        else
        {
            mExamplesTab = false;
            DrawBrowseTab(context, accepted, doubleClicked);
        }

        // Bottom action bar.
        ImGui::Separator();
        if(!mExamplesTab && isSavePurpose(mPurpose))
        {
            if(ui::button(context, "dialog/new_folder", "New Folder", ui::Icon::FOLDER, !mCreatingFolder))
            {
                mCreatingFolder = true;
                mNewFolderName.clear();
                mErrorText.clear();
            }
            ImGui::SameLine();
        }
        else if(!mExamplesTab)
        {
            ImGui::AlignTextToFramePadding();
            ImGui::TextDisabled("%llu items", static_cast<unsigned long long>(mEntries.size()));
            ImGui::SameLine();
        }
        else
        {
            uint32_t visibleExamples = 0;
            for(uint64_t i = 0; i < mExamples.size(); ++i)
            {
                if(IsExampleVisible(static_cast<int32_t>(i)))
                {
                    ++visibleExamples;
                }
            }
            ImGui::AlignTextToFramePadding();
            if(visibleExamples == mExamples.size())
            {
                ImGui::TextDisabled("%u %s", visibleExamples, visibleExamples == 1 ? "example" : "examples");
            }
            else
            {
                ImGui::TextDisabled("%u of %llu examples", visibleExamples, static_cast<unsigned long long>(mExamples.size()));
            }
            ImGui::SameLine();
        }

        const bool canAccept = mExamplesTab ? IsExampleVisible(mSelectedExample) : !mFileName.empty();
        const char* okLabel = getAcceptLabel(mPurpose);
        const float okW = ImGui::CalcTextSize(okLabel).x + 28.0f * scale;
        const float cancelW = ImGui::CalcTextSize("Cancel").x + 28.0f * scale;
        const float buttonsW = okW + cancelW + ImGui::GetStyle().ItemSpacing.x;
        const float rightCursor = ImGui::GetCursorPosX() + ImGui::GetContentRegionAvail().x - buttonsW;
        if(rightCursor > ImGui::GetCursorPosX())
        {
            ImGui::SetCursorPosX(rightCursor);
        }

        if(ui::button(context, "dialog/ok", okLabel, ui::Icon::NONE, canAccept, true) || doubleClicked)
        {
            accepted = true;
        }
        ImGui::SameLine();
        const bool cancelled = ui::button(context, "dialog/cancel", "Cancel") || ImGui::IsKeyPressed(ImGuiKey_Escape, false);

        if(accepted)
        {
            std::string chosenPath;
            if(TryAccept(chosenPath))
            {
                result.Action = FileDialogAction::ACCEPTED;
                result.Purpose = mPurpose;
                result.Path = std::move(chosenPath);
                mPurpose = FileDialogPurpose::NONE;
                mOpen = false;
                ImGui::CloseCurrentPopup();
            }
        }
        else if(cancelled)
        {
            result.Action = FileDialogAction::CANCELLED;
            result.Purpose = mPurpose;
            mPurpose = FileDialogPurpose::NONE;
            mOpen = false;
            ImGui::CloseCurrentPopup();
        }

        ImGui::EndPopup();
        return result;
    }
}
