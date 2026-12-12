#include "exporter.h"

#include <algorithm>
#include <cstdlib>
#include <fstream>
#include <map>
#include <set>
#include <system_error>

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

#include "exportnotices.h"
#include "mse/asset/assetregistry.h"
#include "mse/core/checksum.h"
#include "mse/core/fileio.h"
#include "mse/core/filesource.h"
#include "mse/core/version.h"
#include "mse/editor/editorapp.h"
#include "mse/scene/blockrules.h"
#include "mse/scene/reflection.h"
#include "mse/scene/scenefile.h"
#include "mse/script/scripthost.h"

namespace mse::editor
{
    namespace
    {
#ifdef _WIN32
        constexpr std::string_view RuntimeProgramName = "msim-runtime.exe";

        std::filesystem::path getSelfExecutablePath()
        {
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
                    return std::filesystem::path(buffer);
                }
                buffer.resize(buffer.size() * 2, L'\0');
            }
            return {};
        }
#else
        constexpr std::string_view RuntimeProgramName = "msim-runtime";
#endif
        // The pack's description is a few hundred bytes; a reader of a foreign pack takes at most this.
        constexpr uint64_t MaxInfoBytes = 1ull * 1024 * 1024;
        constexpr uint32_t MaxShownLineBytes = 200;

        // What a caller wrote, in a message: at most 200 bytes of it.
        std::string inQuotes(std::string_view text)
        {
            return "'" + std::string(text.substr(0, 200)) + "'";
        }

        // Adds to a list of the report while it is shorter than MaxExportReportLines; `count` counts every value,
        // so that a line can say how many more there were.
        template <typename T>
        void addBounded(std::vector<T>& list, T value, uint64_t& count)
        {
            ++count;
            if(list.size() < MaxExportReportLines)
            {
                list.push_back(std::move(value));
            }
        }

        std::string lowerExtension(std::string_view name)
        {
            const uint64_t dot = name.rfind('.');
            const uint64_t slash = name.find_last_of("/\\");
            if(dot == std::string_view::npos || (slash != std::string_view::npos && dot < slash))
            {
                return {};
            }
            std::string extension(name.substr(dot));
            for(char& c : extension)
            {
                c = c >= 'A' && c <= 'Z' ? static_cast<char>(c - 'A' + 'a') : c;
            }
            return extension;
        }

        bool isAbsoluteOrRootedPath(std::string_view text)
        {
            if(text.empty())
            {
                return false;
            }
            if(text.front() == '/' || text.front() == '\\')
            {
                return true;
            }
            if(text.size() >= 2 && text[1] == ':' && ((text[0] >= 'A' && text[0] <= 'Z') || (text[0] >= 'a' && text[0] <= 'z')))
            {
                return true;
            }
            const std::filesystem::path path(text);
            return path.is_absolute() || path.has_root_directory() || path.has_root_name();
        }

        bool hasControlCharacter(std::string_view text)
        {
            return std::any_of(text.begin(), text.end(), [](char c)
                               {
                                   return static_cast<uint8_t>(c) < 0x20 || c == 0x7f;
                               });
        }

        // --- Lua source ---

        bool isNameStart(char c)
        {
            return (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || c == '_';
        }

        bool isNamePart(char c)
        {
            return isNameStart(c) || (c >= '0' && c <= '9');
        }

        bool isSpace(char c)
        {
            return c == ' ' || c == '\t' || c == '\r' || c == '\n' || c == '\f' || c == '\v';
        }

        // The level of a long bracket that opens at `at` ("[[": 0, "[==[": 2), or -1 if none does.
        int32_t longBracketLevel(std::string_view text, uint64_t at)
        {
            if(at >= text.size() || text[at] != '[')
            {
                return -1;
            }
            uint64_t i = at + 1;
            while(i < text.size() && text[i] == '=')
            {
                i++;
            }
            return i < text.size() && text[i] == '[' ? static_cast<int32_t>(i - at - 1) : -1;
        }

        // The long bracket that opens at `at` with `level`: where its content starts and ends, and the position
        // after it (the end of the text if it is not closed). Counts the lines it spans.
        uint64_t skipLongBracket(std::string_view text, uint64_t at, int32_t level, uint32_t& line, uint64_t& contentBegin, uint64_t& contentEnd, bool& closed)
        {
            const std::string close = "]" + std::string(static_cast<uint64_t>(level), '=') + "]";
            uint64_t i = at + static_cast<uint64_t>(level) + 2;
            contentBegin = i;
            while(i < text.size() && text.compare(i, close.size(), close) != 0)
            {
                line += text[i] == '\n' ? 1 : 0;
                i++;
            }
            contentEnd = i;
            closed = i < text.size();
            return std::min<uint64_t>(i + close.size(), text.size());
        }

        // The position after the quoted string that opens at `at`; `closed` is false if the line or the text ends
        // first. `escapes`: the string holds a backslash.
        uint64_t skipQuoted(std::string_view text, uint64_t at, uint32_t& line, bool& closed, bool& escapes)
        {
            const char quote = text[at];
            uint64_t i = at + 1;
            escapes = false;
            while(i < text.size() && text[i] != quote && text[i] != '\n')
            {
                // an escaped character, a line break after a backslash included
                if(text[i] == '\\' && i + 1 < text.size())
                {
                    escapes = true;
                    i++;
                    line += text[i] == '\n' ? 1 : 0;
                }
                i++;
            }
            closed = i < text.size() && text[i] == quote;
            return closed ? i + 1 : i;
        }

        void skipSpaces(std::string_view text, uint64_t& i)
        {
            while(i < text.size() && isSpace(text[i]))
            {
                i++;
            }
        }

        // The string literal at `i`, if one starts there and is closed: its content, and `i` after it. False
        // otherwise, and for a quoted string with a backslash (its value is not its text).
        bool readLiteral(std::string_view text, uint64_t& i, std::string& content)
        {
            if(i >= text.size())
            {
                return false;
            }
            uint32_t line = 0;
            bool closed = false;
            if(text[i] == '"' || text[i] == '\'')
            {
                bool escapes = false;
                const uint64_t end = skipQuoted(text, i, line, closed, escapes);
                if(!closed || escapes)
                {
                    return false;
                }
                content = std::string(text.substr(i + 1, end - i - 2));
                i = end;
                return true;
            }
            const int32_t level = longBracketLevel(text, i);
            if(level < 0)
            {
                return false;
            }
            uint64_t contentBegin = 0;
            uint64_t contentEnd = 0;
            const uint64_t end = skipLongBracket(text, i, level, line, contentBegin, contentEnd, closed);
            if(!closed)
            {
                return false;
            }
            content = std::string(text.substr(contentBegin, contentEnd - contentBegin));
            i = end;
            return true;
        }

        // The line of the text that holds position `at`, without the white space around it.
        std::string shownLine(std::string_view text, uint64_t at)
        {
            uint64_t begin = at;
            while(begin > 0 && text[begin - 1] != '\n')
            {
                begin--;
            }
            uint64_t end = at;
            while(end < text.size() && text[end] != '\n')
            {
                end++;
            }
            while(begin < end && isSpace(text[begin]))
            {
                begin++;
            }
            while(end > begin && isSpace(text[end - 1]))
            {
                end--;
            }
            return std::string(text.substr(begin, std::min<uint64_t>(end - begin, MaxShownLineBytes)));
        }

        // --- cooking ---

        // The file part of an asset reference: what stands before "#texture<N>".
        std::string_view filePart(std::string_view reference)
        {
            const uint64_t marker = reference.rfind(TextureMarker);
            return marker == std::string_view::npos ? reference : reference.substr(0, marker);
        }

        // Loads one asset reference the way the program that plays the pack will: a glTF file as a model, an
        // image as a texture, a panorama as an environment, "<glTF file>#texture<N>" as that file's texture. The
        // kind is told by the reference itself, as the registry tells it (AssetRegistry::Load): the marker and
        // the file's extension. False with the reason.
        bool loadAsset(AssetRegistry& assets, const std::string& reference, std::string& reason)
        {
            if(!AssetRegistry::Normalize(reference).has_value())
            {
                reason = "the reference is not the name of a file";
                return false;
            }
            const std::string file(filePart(reference));
            const std::string extension = lowerExtension(file);
            const bool model = extension == ".gltf" || extension == ".glb";
            if(file.size() != reference.size())
            {
                if(assets.GetModel(file) == nullptr)
                {
                    reason = assets.GetError(file);
                    reason = reason.empty() ? "the file is not a glTF file" : reason;
                    return false;
                }
                if(!assets.GetTexture(reference).has_value())
                {
                    reason = "the glTF file has no such texture";
                    return false;
                }
                return true;
            }
            bool loaded = false;
            if(model)
            {
                loaded = assets.GetModel(reference) != nullptr;
            }
            else if(extension == ".png" || extension == ".jpg" || extension == ".jpeg")
            {
                loaded = assets.GetTexture(reference).has_value();
            }
            else if(extension == ".hdr")
            {
                loaded = assets.GetHdrImage(reference) != nullptr;
            }
            else
            {
                reason = "it is not a file the program reads as an asset (.gltf, .glb, .png, .jpg, .jpeg, .hdr)";
                return false;
            }
            if(!loaded)
            {
                reason = assets.GetError(reference);
                reason = reason.empty() ? "the file cannot be loaded" : reason;
            }
            return loaded;
        }

        // Reads a script file through the confined source, with the script host's reasons (resolveScriptFile).
        bool readScript(const FileSource& files, const std::string& name, std::string& text, std::string& reason)
        {
            const FileStat stat = files.Stat(name);
            switch(stat.Status)
            {
            case FileStatus::OK:
                break;
            case FileStatus::UNREADABLE:
                reason = "'" + name + "' cannot be resolved: " + stat.Detail;
                return false;
            case FileStatus::OUTSIDE:
                reason = "'" + name + "' is outside the project directory";
                return false;
            case FileStatus::NOT_A_FILE:
                reason = "'" + name + "' is not a file";
                return false;
            case FileStatus::MISSING:
                reason = "the script file '" + name + "' does not exist";
                return false;
            }
            if(stat.Size > MaxScriptFileBytes)
            {
                reason = "the script file '" + name + "' is larger than " + std::to_string(MaxScriptFileBytes) + " bytes";
                return false;
            }
            //the confined source names a file by its path with every link resolved, and the script host keeps one
            //module per such name: a link inside the project is the module of the file it leads to. A pack has no
            //links - it would hold the file twice, as two modules - so the exported run would differ from the
            //editor's (AGENTS.md rule 30): such a script is refused
            if(const std::optional<std::string> asked = normalizeFileName(name); !asked.has_value() || *asked != stat.Name)
            {
                reason = "'" + name + "' is a link to '" + stat.Name + "': an exported program has no links, so the script would be another module there than in the editor - name the file it leads to";
                return false;
            }
            std::string readError;
            const std::optional<std::vector<uint8_t>> data = files.Read(name, MaxScriptFileBytes, readError);
            if(!data.has_value())
            {
                reason = "the script file '" + name + "' cannot be read";
                return false;
            }
            text.assign(reinterpret_cast<const char*>(data->data()), data->size());  // bytes as characters
            return true;
        }

        struct Cook
        {
            const ExportOptions& Options;
            ExportReport& Report;
            std::string& Error;
            // The script files that were read (normalized names) and those still to scan.
            std::set<std::string> Scripts;
            std::vector<std::string> Pending;

            // A reference that does not load: an error, or an entry of the report. Returns whether the export
            // goes on.
            bool Missing(ExportLeftOut entry, const std::string& message)
            {
                if(!Options.AllowMissing)
                {
                    Error = message + " (\"allow_missing\": true exports without it)";
                    return false;
                }
                addBounded(Report.LeftOut, std::move(entry), Report.LeftOutCount);
                return true;
            }

            // Reads a script file and queues it for the scan of its requires. False with `reason` if it cannot
            // be read; true without reading for one that was read before.
            bool AddScript(const FileSource& files, const std::string& name, std::string& reason, bool& tooMany)
            {
                tooMany = false;
                const std::optional<std::string> key = normalizeFileName(name);
                if(!key.has_value())
                {
                    reason = "the name of the script file is not the name of a file";
                    return false;
                }
                if(Scripts.contains(*key))
                {
                    return true;
                }
                if(Scripts.size() >= MaxExportScriptFiles)
                {
                    tooMany = true;
                    reason = "the scripts of the scene are more than " + std::to_string(MaxExportScriptFiles) + " files";
                    return false;
                }
                std::string text;
                if(!readScript(files, *key, text, reason))
                {
                    return false;
                }
                Scripts.insert(*key);
                Pending.push_back(*key);
                return true;
            }
        };

        // Every asset field of every component, in scene order: assets through the registry, script files into
        // the cook's queue.
        bool collectReferences(const Scene& scene, AssetRegistry& assets, const FileSource& scriptFiles, Cook& cook)
        {
            for(const Entity entity : scene.GetEntitiesInOrder())
            {
                for(const ComponentInfo& component : getComponentTable())
                {
                    if(component.Singleton)
                    {
                        continue;
                    }
                    const void* data = scene.GetComponent(entity, component);
                    if(data == nullptr)
                    {
                        continue;
                    }
                    // components whose asset fields are read by the script host rather than the asset registry
                    const bool isScriptComponent = std::string_view(component.Name) == "Script";
                    const bool isBlockComponent = std::string_view(component.Name) == "Block";
                    const BlockComponent* blockData = isBlockComponent ? static_cast<const BlockComponent*>(data) : nullptr;
                    const bool isScriptBlock = blockData != nullptr && blockData->Kind == BlockKind::SCRIPT;
                    const bool script = isScriptComponent || isScriptBlock;
                    for(const FieldInfo& field : component.Fields)
                    {
                        if(field.Type != FieldType::ASSET)
                        {
                            continue;
                        }
                        if(isBlockComponent && !isScriptBlock)
                        {
                            continue;
                        }
                        const FieldValue value = field.Get(data);
                        const std::string* reference = std::get_if<std::string>(&value);
                        if(reference == nullptr || reference->empty() || reference->rfind(PrimitivePrefix, 0) == 0)
                        {
                            continue;
                        }
                        const std::string fieldName = std::string(component.Name) + "." + field.Name;
                        const std::string where = "entity " + inQuotes(scene.GetName(entity)) + " (" + fieldName + "): the reference " + inQuotes(*reference);
                        if(isAbsoluteOrRootedPath(filePart(*reference)))
                        {
                            cook.Error = where + " is an absolute path: a pack holds files by their path relative to the model's directory";
                            return false;
                        }
                        std::string reason;
                        bool loaded = false;
                        if(script)
                        {
                            bool tooMany = false;
                            loaded = cook.AddScript(scriptFiles, *reference, reason, tooMany);
                            if(tooMany)
                            {
                                cook.Error = reason;
                                return false;
                            }
                        }
                        else
                        {
                            loaded = loadAsset(assets, *reference, reason);
                        }
                        if(!loaded && !cook.Missing({*reference, scene.GetName(entity), fieldName, reason}, where + " cannot be loaded: " + reason))
                        {
                            return false;
                        }
                    }
                    if(isScriptBlock && !blockData->ScriptCode.empty())
                    {
                        const std::string origin = "block:" + scene.GetName(entity);
                        for(const RequireUse& use : scanRequires(blockData->ScriptCode))
                        {
                            if(!use.Literal)
                            {
                                addBounded(cook.Report.DynamicRequires, ExportDynamicRequire{origin, use.Line, use.Text}, cook.Report.DynamicRequireCount);
                                continue;
                            }
                            const std::string where = origin + ":" + std::to_string(use.Line) + ": require " + inQuotes(use.Module);
                            std::string moduleFile;
                            std::string reason;
                            bool loaded = false;
                            if(!getModuleFile(use.Module, moduleFile))
                            {
                                reason = "the module name is not valid";
                            }
                            else
                            {
                                bool tooMany = false;
                                loaded = cook.AddScript(scriptFiles, moduleFile, reason, tooMany);
                                if(tooMany)
                                {
                                    cook.Error = reason;
                                    return false;
                                }
                            }
                            if(!loaded && !cook.Missing({use.Module, scene.GetName(entity), "Block.script_code", where + ": " + reason}, where + ": " + reason))
                            {
                                return false;
                            }
                        }
                    }
                }
            }
            return true;
        }

        // The modules the queued script files require, and theirs.
        bool followRequires(const RecordingFileSource& scriptFiles, Cook& cook)
        {
            // every pass takes one file from the queue, and a file enters the queue once: at most
            // MaxExportScriptFiles passes
            while(!cook.Pending.empty())
            {
                const std::string file = std::move(cook.Pending.back());
                cook.Pending.pop_back();
                const auto found = scriptFiles.GetFiles().find(file);
                if(found == scriptFiles.GetFiles().end())
                {
                    // beyond the recorder's bounds: reported when the files are counted
                    continue;
                }
                const std::string_view text(reinterpret_cast<const char*>(found->second.data()), found->second.size());  // bytes as characters
                for(const RequireUse& use : scanRequires(text))
                {
                    if(!use.Literal)
                    {
                        addBounded(cook.Report.DynamicRequires, ExportDynamicRequire{file, use.Line, use.Text}, cook.Report.DynamicRequireCount);
                        continue;
                    }
                    const std::string where = file + ":" + std::to_string(use.Line) + ": require " + inQuotes(use.Module);
                    std::string moduleFile;
                    std::string reason;
                    bool loaded = false;
                    if(!getModuleFile(use.Module, moduleFile))
                    {
                        reason = "the module name is not valid";
                    }
                    else
                    {
                        bool tooMany = false;
                        loaded = cook.AddScript(scriptFiles, moduleFile, reason, tooMany);
                        if(tooMany)
                        {
                            cook.Error = reason;
                            return false;
                        }
                    }
                    if(!loaded && !cook.Missing({use.Module, "", "", where + ": " + reason}, where + ": " + reason))
                    {
                        return false;
                    }
                }
            }
            return true;
        }

        // The files and directories of the include list, read through the confined source.
        bool addIncluded(const std::filesystem::path& projectDirectory, const RecordingFileSource& files, const ExportOptions& options, std::string& error)
        {
            for(const std::string& name : options.Include)
            {
                const std::string where = "include " + inQuotes(name);
                const std::optional<std::string> key = normalizeFileName(name);
                if(!key.has_value())
                {
                    error = where + ": not the name of a file or a directory";
                    return false;
                }
                // a name that leaves the project directory is none of its files, wherever it leads back to
                if(key->rfind("..", 0) == 0 || isAbsoluteOrRootedPath(*key))
                {
                    error = where + ": it is outside the project directory";
                    return false;
                }
                const FileStat stat = files.Stat(*key);
                std::vector<std::string> names;
                switch(stat.Status)
                {
                case FileStatus::OK:
                    names.push_back(*key);
                    break;
                case FileStatus::MISSING:
                    error = where + ": there is no such file or directory in the project directory";
                    return false;
                case FileStatus::OUTSIDE:
                    error = where + ": it is outside the project directory";
                    return false;
                case FileStatus::UNREADABLE:
                    error = where + ": it cannot be resolved: " + stat.Detail;
                    return false;
                case FileStatus::NOT_A_FILE:
                {
                    std::error_code code;
                    const std::filesystem::path directory = projectDirectory / std::filesystem::path(*key);
                    std::filesystem::recursive_directory_iterator walk(directory, std::filesystem::directory_options::skip_permission_denied, code);
                    if(code)
                    {
                        error = where + ": it is neither a file nor a directory that can be read";
                        return false;
                    }
                    // the walk ends with the directory's entries or at the bound, whichever comes first
                    for(; !code && walk != std::filesystem::recursive_directory_iterator(); walk.increment(code))
                    {
                        if(!walk->is_regular_file(code))
                        {
                            continue;
                        }
                        if(names.size() >= MaxExportIncludedFiles)
                        {
                            error = where + ": the directory holds more than " + std::to_string(MaxExportIncludedFiles) + " files";
                            return false;
                        }
                        const std::optional<std::string> entry = normalizeFileName(*key + "/" + walk->path().lexically_relative(directory).generic_string());
                        if(!entry.has_value())
                        {
                            error = where + ": the directory holds a file whose name a pack cannot carry (" + inQuotes(walk->path().filename().string()) + ")";
                            return false;
                        }
                        names.push_back(*entry);
                    }
                    if(code)
                    {
                        error = where + ": the directory cannot be read: " + code.message();
                        return false;
                    }
                    // the order of a directory's entries is the file system's: sorted, the pack's bytes do not depend on it
                    std::sort(names.begin(), names.end());
                    break;
                }
                }
                for(const std::string& entry : names)
                {
                    std::string readError;
                    if(!files.Read(entry, MaxPackEntryBytes, readError).has_value())
                    {
                        const FileStat entryStat = files.Stat(entry);
                        error = where + ": the file " + inQuotes(entry) + (entryStat.Status == FileStatus::OUTSIDE ? " leads outside the project directory" : " cannot be read");
                        return false;
                    }
                }
            }
            return true;
        }

        bool checkOptions(const ExportOptions& options, std::string& error)
        {
            if(options.Width < MinExportWindowSize || options.Width > MaxExportWindowSize || options.Height < MinExportWindowSize || options.Height > MaxExportWindowSize)
            {
                error = "the window's width and height must be between " + std::to_string(MinExportWindowSize) + " and " + std::to_string(MaxExportWindowSize);
                return false;
            }
            for(const std::string* text : {&options.Name, &options.Title})
            {
                if(text->size() > MaxExportNameBytes || !isValidUtf8(*text) || hasControlCharacter(*text))
                {
                    error = "the name and the title must be text of at most " + std::to_string(MaxExportNameBytes) + " bytes without control characters";
                    return false;
                }
            }
            if(options.ScriptInstructions < MinScriptCallInstructions || options.ScriptInstructions > MaxScriptCallInstructions)
            {
                error = "the scripts' instruction budget must be between " + std::to_string(MinScriptCallInstructions) + " and " + std::to_string(MaxScriptCallInstructions);
                return false;
            }
            const double megabyte = 1024.0 * 1024.0;
            if(!(options.ScriptMemoryMb >= static_cast<double>(MinScriptMemoryBytes) / megabyte && options.ScriptMemoryMb <= static_cast<double>(MaxScriptMemoryBytes) / megabyte))
            {
                error = "the scripts' memory must be between 1 and 1024 MiB";
                return false;
            }
            if(!(options.Speed >= 0.01 && options.Speed <= 100.0))
            {
                error = "the playback speed must be between 0.01 and 100";
                return false;
            }
            if(options.MaxPackBytes == 0 || options.MaxPackBytes > MaxPackBytes)
            {
                error = "the largest pack size must be between 1 byte and " + std::to_string(MaxPackBytes) + " bytes";
                return false;
            }
            return true;
        }

        Json makeInfo(const ExportOptions& options)
        {
            const std::string name = options.Name.empty() ? std::string("scene") : options.Name;
            Json info = Json::object();
            info["format"] = "msimpak-info";
            info["version"] = 1;
            info["name"] = name;
            info["title"] = options.Title.empty() ? name : options.Title;
            info["width"] = options.Width;
            info["height"] = options.Height;
            info["hud"] = options.Hud;
            info["mechanism"] = std::string(getMechanismModeName(options.Mechanism));
            info["quality"] = std::string(getQualityPresetName(options.Quality));
            info["seed"] = options.Seed;
            info["script_instructions"] = options.ScriptInstructions;
            info["script_memory_mb"] = options.ScriptMemoryMb;
            info["program_version"] = getVersion();
            info["msim_core_version"] = getMsimCoreVersion();
            // Optional v1 extensions: omitted when equal to legacy defaults so existing pack hashes stay bit-for-bit identical.
            if(!options.Visualization)
            {
                info["visualization"] = false;
            }
            if(options.Controls)
            {
                info["controls"] = true;
            }
            if(options.Loop)
            {
                info["loop"] = true;
            }
            if(options.StartPaused)
            {
                info["start_paused"] = true;
            }
            if(options.Speed != 1.0)
            {
                info["speed"] = options.Speed;
            }
            if(options.AllowExternalOutputs)
            {
                info["allow_external_outputs"] = true;
            }
            if(!options.AllowCameraControl)
            {
                info["allow_camera_control"] = false;
            }
            if(options.Fullscreen)
            {
                info["fullscreen"] = true;
            }
            if(!options.VSync)
            {
                info["vsync"] = false;
            }
            if(options.Infinite)
            {
                info["infinite"] = true;
            }
            if(!options.Record)
            {
                info["record"] = false;
            }
            return info;
        }

        Json entriesJson(const std::vector<ExportEntry>& entries)
        {
            Json list = Json::array();
            for(const ExportEntry& entry : entries)
            {
                Json item = Json::object();
                item["name"] = entry.Name;
                item["kind"] = std::string(getPackEntryKindName(entry.Kind));
                item["bytes"] = entry.Bytes;
                item["crc32"] = entry.Crc;
                list.push_back(std::move(item));
            }
            return list;
        }

        Json leftOutJson(const std::vector<ExportLeftOut>& leftOut)
        {
            Json list = Json::array();
            for(const ExportLeftOut& entry : leftOut)
            {
                Json item = Json::object();
                item["reference"] = entry.Reference;
                item["entity"] = entry.Entity;
                item["field"] = entry.Field;
                item["reason"] = entry.Reason;
                list.push_back(std::move(item));
            }
            return list;
        }

        std::vector<uint8_t> toBytes(std::string_view text)
        {
            return std::vector<uint8_t>(text.begin(), text.end());
        }
    }

    Json ExportReport::ToJson() const
    {
        Json json = Json::object();
        json["bytes"] = PackBytes;
        json["sha256"] = Sha256;
        json["entries"] = entriesJson(Entries);
        json["left_out"] = leftOutJson(LeftOut);
        Json dynamic = Json::array();
        for(const ExportDynamicRequire& use : DynamicRequires)
        {
            Json item = Json::object();
            item["file"] = use.File;
            item["line"] = use.Line;
            item["text"] = use.Text;
            dynamic.push_back(std::move(item));
        }
        json["dynamic_requires"] = std::move(dynamic);
        Json dropped = Json::array();
        for(const std::string& line : Dropped)
        {
            dropped.push_back(line);
        }
        json["dropped"] = std::move(dropped);
        Json warnings = Json::array();
        for(const std::string& line : Warnings)
        {
            warnings.push_back(line);
        }
        json["warnings"] = std::move(warnings);
        return json;
    }

    std::vector<RequireUse> scanRequires(std::string_view text)
    {
        std::vector<RequireUse> uses;
        uint32_t line = 1;
        uint64_t i = 0;
        // the last character that was not white space or a comment
        char before = 0;
        // every pass moves `i` forward by at least one character
        while(i < text.size() && uses.size() < MaxRequireUses)
        {
            const char c = text[i];
            if(c == '\n')
            {
                line++;
                i++;
            }
            else if(c == '-' && i + 1 < text.size() && text[i + 1] == '-')
            {
                const int32_t level = longBracketLevel(text, i + 2);
                if(level >= 0)
                {
                    uint64_t contentBegin = 0;
                    uint64_t contentEnd = 0;
                    bool closed = false;
                    i = skipLongBracket(text, i + 2, level, line, contentBegin, contentEnd, closed);
                }
                else
                {
                    while(i < text.size() && text[i] != '\n')
                    {
                        i++;
                    }
                }
            }
            else if(c == '"' || c == '\'')
            {
                bool closed = false;
                bool escapes = false;
                const uint64_t start = i;
                const uint32_t startLine = line;
                i = skipQuoted(text, i, line, closed, escapes);
                // t["require"]: the function by an index, listed as a use that cannot be followed
                if(before == '[' && closed && text.substr(start + 1, i - start - 2) == "require")
                {
                    RequireUse use;
                    use.Line = startLine;
                    use.Text = shownLine(text, start);
                    uses.push_back(std::move(use));
                }
                before = c;
            }
            else if(c == '[' && longBracketLevel(text, i) >= 0)
            {
                uint64_t contentBegin = 0;
                uint64_t contentEnd = 0;
                bool closed = false;
                i = skipLongBracket(text, i, longBracketLevel(text, i), line, contentBegin, contentEnd, closed);
                before = ']';
            }
            else if(isNameStart(c))
            {
                const uint64_t start = i;
                while(i < text.size() && isNamePart(text[i]))
                {
                    i++;
                }
                // letters that follow a digit are the rest of a number ("1e5"), not a name
                const bool name = start == 0 || !isNamePart(text[start - 1]);
                // a field "require" (t.require, t:require): the global function through _G or _ENV is followed
                // like require itself; any other table's is listed as a use that cannot be followed - it may be
                // require under another name
                bool global = before != '.' && before != ':';
                bool field = false;
                if(name && !global && text.substr(start, i - start) == "require")
                {
                    const uint64_t dot = text.rfind(before, start - 1);
                    uint64_t owner = dot == std::string_view::npos ? 0 : dot;
                    while(owner > 0 && isSpace(text[owner - 1]))
                    {
                        owner--;
                    }
                    uint64_t ownerStart = owner;
                    while(ownerStart > 0 && isNamePart(text[ownerStart - 1]))
                    {
                        ownerStart--;
                    }
                    const std::string_view ownerName = text.substr(ownerStart, owner - ownerStart);
                    global = before == '.' && (ownerName == "_G" || ownerName == "_ENV");
                    field = !global;
                }
                if(name && field)
                {
                    RequireUse use;
                    use.Line = line;
                    use.Text = shownLine(text, start);
                    uses.push_back(std::move(use));
                }
                else if(name && text.substr(start, i - start) == "require" && global)
                {
                    RequireUse use;
                    use.Line = line;
                    use.Text = shownLine(text, start);
                    // require "name", require [[name]], or require("name") with nothing else between the brackets
                    uint64_t at = i;
                    skipSpaces(text, at);
                    std::string module;
                    if(at < text.size() && text[at] == '(')
                    {
                        at++;
                        skipSpaces(text, at);
                        if(readLiteral(text, at, module))
                        {
                            skipSpaces(text, at);
                            use.Literal = at < text.size() && text[at] == ')';
                        }
                    }
                    else
                    {
                        use.Literal = readLiteral(text, at, module);
                    }
                    if(use.Literal)
                    {
                        use.Module = std::move(module);
                    }
                    uses.push_back(std::move(use));
                }
                before = text[i - 1];
            }
            else
            {
                before = isSpace(c) ? before : c;
                i++;
            }
        }
        return uses;
    }

    bool getModuleFile(std::string_view module, std::string& file)
    {
        // the rule of the script host's require (resolveScriptModule)
        bool valid = !module.empty() && module.size() <= 256 && module.front() != '/' && module.front() != '.' && module.back() != '.' && module.back() != '/' && module.find("..") == std::string_view::npos;
        for(const char c : module)
        {
            valid = valid && ((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_' || c == '.' || c == '/' || c == '-');
        }
        if(!valid)
        {
            return false;
        }
        file = std::string(module);
        std::replace(file.begin(), file.end(), '.', '/');
        file += ".lua";
        return true;
    }

    std::unique_ptr<Scene> cookScene(const Scene& document, std::vector<std::string>& dropped)
    {
        std::unique_ptr<Scene> scene = document.Clone();
        const Json& editorData = document.GetEditorData();
        if(editorData.is_object() && !editorData.empty())
        {
            std::string line = "editor data: ";
            uint32_t count = 0;
            for(auto member = editorData.begin(); member != editorData.end(); ++member)
            {
                line += (count > 0 ? ", " : "") + member.key().substr(0, 64);
                count++;
            }
            dropped.push_back(std::move(line));
        }
        scene->SetEditorData(Json::object());
        if(const ComponentInfo* layout = findComponent("NodeLayout"))
        {
            uint32_t removed = 0;
            for(const Entity entity : scene->GetEntitiesInOrder())
            {
                removed += scene->RemoveComponent(entity, *layout) ? 1 : 0;
            }
            if(removed > 0)
            {
                dropped.push_back("NodeLayout components: " + std::to_string(removed));
            }
        }
        return scene;
    }

    bool cookPack(const Scene& document, const std::filesystem::path& projectDirectory, const ExportOptions& options, std::vector<uint8_t>& pack, ExportReport& report, std::string& error)
    {
        report = ExportReport();
        pack.clear();
        if(!checkOptions(options, error))
        {
            return false;
        }

        // the scene
        const std::unique_ptr<Scene> scene = cookScene(document, report.Dropped);
        std::vector<uint8_t> sceneBytes;
        if(!writeSceneBinary(*scene, sceneBytes, error))
        {
            return false;
        }

        // the files: assets as the registry reads them (beside the project directory too), scripts and included
        // files from inside the project directory only
        const std::shared_ptr<RecordingFileSource> assetFiles = std::make_shared<RecordingFileSource>(std::make_shared<DirectoryFileSource>(projectDirectory, false, options.Fence), MaxExportEntries, options.MaxPackBytes);
        const std::shared_ptr<RecordingFileSource> scriptFiles = std::make_shared<RecordingFileSource>(std::make_shared<DirectoryFileSource>(projectDirectory, true, options.Fence), MaxExportEntries, options.MaxPackBytes);
        AssetRegistry assets;
        assets.SetFileSource(assetFiles);
        Cook cook{options, report, error, {}, {}};
        if(!collectReferences(*scene, assets, *scriptFiles, cook) || !followRequires(*scriptFiles, cook) || !addIncluded(projectDirectory, *scriptFiles, options, error))
        {
            return false;
        }
        if(report.DynamicRequireCount > 0)
        {
            report.Warnings.push_back(std::to_string(report.DynamicRequireCount) + " calls of require have a module name that is computed when the script runs: they cannot be followed, and the files they load must be named by the include list");
        }
        //the lists are bounded: a line says how many were not listed
        if(report.DynamicRequireCount > report.DynamicRequires.size())
        {
            report.Warnings.push_back("dynamic_requires lists " + std::to_string(report.DynamicRequires.size()) + " of " + std::to_string(report.DynamicRequireCount) + " calls (at most " + std::to_string(MaxExportReportLines) + ")");
        }
        if(report.LeftOutCount > report.LeftOut.size())
        {
            report.Warnings.push_back("left_out lists " + std::to_string(report.LeftOut.size()) + " of " + std::to_string(report.LeftOutCount) + " references (at most " + std::to_string(MaxExportReportLines) + ")");
        }
        // The exported program draws the scene's meshes, and its mechanism where the options ask for it: a scene
        // with neither shows only the status window.
        if(options.Visualization && !isExportDrawn(*scene, options.Mechanism))
        {
            report.Warnings.push_back(std::string(NoMeshWarning));
        }
        for(const auto [entity, block] : scene->GetRegistry().view<const BlockComponent>().each())
        {
            if(isExternalOutputBlock(block.Kind))
            {
                if(options.AllowExternalOutputs)
                {
                    report.Warnings.push_back("the scene contains external signal output blocks and this export enables external outputs by default (pass --no-external-outputs to disable)");
                }
                else
                {
                    report.Warnings.push_back("the scene contains external signal output blocks; exported programs disable external outputs by default unless started with --allow-external-outputs");
                }
                break;
            }
        }
        // the decoded assets are not needed any more; the files' bytes are
        assets.Clear();

        const std::string tooLarge = "the files of the scene are more than " + std::to_string(MaxExportEntries) + " files or " + std::to_string(options.MaxPackBytes) + " bytes: the pack would be larger than the export allows";
        if(assetFiles->IsOverflowed() || scriptFiles->IsOverflowed())
        {
            error = tooLarge;
            return false;
        }
        // a file both sources read (an included asset) is in the pack once
        std::map<std::string, const std::vector<uint8_t>*> files;
        for(const RecordingFileSource* source : {assetFiles.get(), scriptFiles.get()})
        {
            for(const auto& [name, data] : source->GetFiles())
            {
                if(name.rfind(PackReservedPrefix, 0) == 0)
                {
                    error = "the project file " + inQuotes(name) + " has a name that starts with '" + std::string(PackReservedPrefix) + "', which stands for the pack's own entries";
                    return false;
                }
                files.emplace(name, &data);
            }
        }
        std::vector<PackEntryData> entries;
        uint64_t bytes = sceneBytes.size();
        for(const auto& [name, data] : files)
        {
            bytes += data->size();
            if(files.size() + 3 > MaxExportEntries || bytes > options.MaxPackBytes)
            {
                error = tooLarge;
                return false;
            }
            entries.push_back({name, PackEntryKind::FILE, *data});
        }

        std::string infoText;
        if(!formatJson(makeInfo(options), JsonStyle::PRETTY, infoText))
        {
            error = "the pack's description cannot be written";
            return false;
        }
        const std::string_view notices = getThirdPartyNotices();
        bytes += infoText.size() + notices.size();
        entries.push_back({std::string(PackSceneName), PackEntryKind::SCENE, std::move(sceneBytes)});
        entries.push_back({std::string(PackInfoName), PackEntryKind::INFO, toBytes(infoText)});
        entries.push_back({std::string(PackNoticesName), PackEntryKind::NOTICES, toBytes(notices)});
        if(entries.size() > MaxExportEntries || bytes > options.MaxPackBytes)
        {
            error = tooLarge;
            return false;
        }

        for(const PackEntryData& entry : entries)
        {
            report.Entries.push_back({entry.Name, entry.Kind, entry.Data.size(), crc32(entry.Data)});
        }
        std::sort(report.Entries.begin(), report.Entries.end(), [](const ExportEntry& a, const ExportEntry& b)
                  {
                      return a.Name < b.Name;
                  });
        if(!buildPack(std::move(entries), pack, error))
        {
            return false;
        }
        if(pack.size() > options.MaxPackBytes)
        {
            pack.clear();
            error = tooLarge;
            return false;
        }
        report.PackBytes = pack.size();
        report.Sha256 = sha256Hex(pack);
        return true;
    }

    bool writeExportedProgram(const std::filesystem::path& runtime, std::span<const uint8_t> pack, const std::filesystem::path& output, uint64_t& runtimeBytes, std::string& error)
    {
        runtimeBytes = 0;
        const std::string shown = inQuotes(runtime.string());
        std::error_code code;
        if(!std::filesystem::is_regular_file(runtime, code))
        {
            error = "the runtime program " + shown + " does not exist or is not a file";
            return false;
        }
        const uint64_t size = std::filesystem::file_size(runtime, code);
        if(code)
        {
            error = "the runtime program " + shown + " cannot be read: " + code.message();
            return false;
        }
        if(size > MaxRuntimeProgramBytes)
        {
            error = "the runtime program " + shown + " is larger than " + std::to_string(MaxRuntimeProgramBytes) + " bytes";
            return false;
        }
        uint64_t packOffset = 0;
        uint64_t packSize = 0;
        std::string trailerError;
        const TrailerStatus trailer = findAppendedPack(runtime, packOffset, packSize, trailerError);
        if(trailer == TrailerStatus::IO)
        {
            error = "the runtime program " + shown + " cannot be read: " + trailerError;
            return false;
        }
        if(trailer != TrailerStatus::NONE)
        {
            error = shown + " carries a pack already: it is an exported program, not the runtime program";
            return false;
        }
        const uint64_t programEnd = getProgramEnd(runtime);
        if(programEnd == 0)
        {
            error = shown + " is not a program file";
            return false;
        }
        if(programEnd != size)
        {
            error = shown + " is not a program file as it was built: its headers end it at byte " + std::to_string(programEnd) + ", and the file has " + std::to_string(size) + " bytes";
            return false;
        }
        const std::optional<std::vector<uint8_t>> program = readBinaryFile(runtime);
        if(!program.has_value() || program->size() != size)
        {
            error = "the runtime program " + shown + " cannot be read";
            return false;
        }

        const std::array<uint8_t, PackTrailerBytes> end = makePackTrailer(size, pack.size());
        const std::filesystem::path directory = output.parent_path();
        if(!directory.empty())
        {
            std::filesystem::create_directories(directory, code);
        }
        //written as every file of the program is: to a new temporary file beside it, made executable, then renamed
        //over the target (mse/core/fileio.h) - a file of the user's named "<output>.part" is never touched
        using std::filesystem::perms;
        const std::span<const uint8_t> parts[3] = {*program, pack, end};
        std::string reason;
        if(!writeFileParts(output, parts, perms::owner_all | perms::group_read | perms::group_exec | perms::others_read | perms::others_exec, reason))
        {
            error = "cannot write the file " + inQuotes(output.string()) + ": " + reason;
            return false;
        }
        runtimeBytes = size;
        return true;
    }

    std::filesystem::path findRuntimeProgram(std::string& error)
    {
        std::error_code code;
        // a pointer into the environment, used at once
        const char* const named = std::getenv("MSE_RUNTIME_PATH");
        if(named != nullptr && named[0] != 0)
        {
            std::filesystem::path path(named);
            if(!std::filesystem::is_regular_file(path, code))
            {
                error = "the runtime program " + inQuotes(path.string()) + ", which MSE_RUNTIME_PATH names, does not exist: pass \"runtime\", or set MSE_RUNTIME_PATH";
                return {};
            }
            return path;
        }
#ifdef _WIN32
        const std::filesystem::path self = getSelfExecutablePath();
        if(self.empty())
        {
            error = "the runtime program '" + std::string(RuntimeProgramName) + "' cannot be looked for next to the editor, whose own file is not known (GetModuleFileNameW failed): pass \"runtime\", or set MSE_RUNTIME_PATH";
            return {};
        }
#else
        const std::filesystem::path self = std::filesystem::read_symlink("/proc/self/exe", code);
        if(code || self.empty())
        {
            error = "the runtime program '" + std::string(RuntimeProgramName) + "' cannot be looked for next to the editor, whose own file is not known (/proc/self/exe cannot be read): pass \"runtime\", or set MSE_RUNTIME_PATH";
            return {};
        }
#endif
        std::filesystem::path path = self.parent_path() / std::filesystem::path(RuntimeProgramName);
        if(!std::filesystem::is_regular_file(path, code))
        {
            error = "the runtime program '" + std::string(RuntimeProgramName) + "' was not found next to the editor (" + self.parent_path().string() + "): pass \"runtime\", or set MSE_RUNTIME_PATH";
            return {};
        }
        return path;
    }

    bool isExportDrawn(const Scene& scene, MechanismMode mechanism)
    {
        bool body = false;
        for(const Entity entity : scene.GetEntitiesInOrder())
        {
            const MeshComponent* mesh = scene.TryGet<MeshComponent>(entity);
            if(mesh != nullptr && !mesh->Asset.empty())
            {
                return true;
            }
            body = body || scene.TryGet<BodyComponent>(entity) != nullptr;
        }
        return mechanism == MechanismMode::AUTO || mechanism == MechanismMode::OFF ? isMechanismDrawn(mechanism, scene) : body;
    }

    Json makeManifest(const ExportOptions& options, const ExportReport& report, uint64_t runtimeBytes, std::string_view noticesFile)
    {
        Json manifest = Json::object();
        manifest["format"] = "msim-export-manifest";
        manifest["version"] = 1;
        manifest["name"] = options.Name.empty() ? std::string("scene") : options.Name;
        manifest["mechanism"] = std::string(getMechanismModeName(options.Mechanism));
        manifest["quality"] = std::string(getQualityPresetName(options.Quality));
        manifest["program_version"] = getVersion();
        manifest["msim_core_version"] = getMsimCoreVersion();
        manifest["runtime_bytes"] = runtimeBytes;
        manifest["pack_offset"] = runtimeBytes;
        manifest["pack_bytes"] = report.PackBytes;
        manifest["pack_sha256"] = report.Sha256;
        manifest["total_bytes"] = runtimeBytes + report.PackBytes + PackTrailerBytes;
        manifest["entries"] = entriesJson(report.Entries);
        manifest["left_out"] = leftOutJson(report.LeftOut);
        manifest["notices"] = noticesFile.empty() ? Json(nullptr) : Json(std::string(noticesFile));
        return manifest;
    }

    bool inspectExport(const std::filesystem::path& path, Json& result, std::string& error)
    {
        uint64_t offset = 0;
        uint64_t size = 0;
        const TrailerStatus trailer = findAppendedPack(path, offset, size, error);
        if(trailer == TrailerStatus::IO || trailer == TrailerStatus::DAMAGED)
        {
            return false;
        }
        const bool executable = trailer == TrailerStatus::FOUND;
        //no trailer: a program file longer than its ELF headers say lost the end of its pack (docs/pack-format.md,
        //as the exported program itself reports it)
        std::error_code code;
        const uint64_t fileSize = std::filesystem::file_size(path, code);
        const uint64_t programEnd = executable ? 0 : getProgramEnd(path);
        if(!code && programEnd != 0 && fileSize > programEnd)
        {
            error = path.generic_string() + ": the file is truncated: " + std::to_string(fileSize - programEnd) + " bytes follow the program (which ends at byte " + std::to_string(programEnd) + "), and they do not end with the trailer that locates a pack";
            return false;
        }
        PackError kind = PackError::NONE;
        const std::shared_ptr<PackReader> pack = PackReader::Open(path, executable ? offset : 0, executable ? size : 0, kind, error);
        if(pack == nullptr)
        {
            return false;
        }
        if(!pack->VerifyAll(error))
        {
            return false;
        }
        const PackEntry* infoEntry = pack->Find(PackInfoName);
        if(infoEntry == nullptr)
        {
            error = "the pack " + inQuotes(path.string()) + " has no description ('" + std::string(PackInfoName) + "')";
            return false;
        }
        std::vector<uint8_t> infoBytes;
        if(!pack->Read(*infoEntry, MaxInfoBytes, infoBytes, error))
        {
            return false;
        }
        std::string parseError;
        std::optional<Json> info = parseJson(std::string_view(reinterpret_cast<const char*>(infoBytes.data()), infoBytes.size()), parseError);  // bytes as characters
        if(!info.has_value() || !info->is_object())
        {
            error = "the description of the pack " + inQuotes(path.string()) + " ('" + std::string(PackInfoName) + "') is not a JSON object";
            return false;
        }
        const std::string sha256 = pack->ComputeSha256(error);
        if(sha256.empty())
        {
            return false;
        }
        std::vector<ExportEntry> entries;
        for(const PackEntry& entry : pack->GetEntries())
        {
            entries.push_back({entry.Name, entry.Kind, entry.Size, entry.Crc});
        }
        result = Json::object();
        result["kind"] = executable ? "executable" : "pack";
        result["pack_offset"] = executable ? offset : 0;
        result["pack_bytes"] = pack->GetPackSize();
        result["sha256"] = sha256;
        result["info"] = std::move(*info);
        result["entries"] = entriesJson(entries);
        result["verified"] = true;
        return true;
    }

    std::string_view getThirdPartyNotices()
    {
        const std::span<const uint8_t> bytes = embedded::thirdPartyNotices();
        return std::string_view(reinterpret_cast<const char*>(bytes.data()), bytes.size());  // bytes as characters
    }

    std::string getExportName(const ExportOptions& options, const std::filesystem::path& documentPath)
    {
        if(!options.Name.empty())
        {
            return options.Name;
        }
        const std::string stem = documentPath.stem().string();
        return stem.empty() ? std::string("scene") : stem;
    }
}
