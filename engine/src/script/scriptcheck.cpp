#include "scriptcheck.h"

#include <algorithm>
#include <cstring>
#include <format>
#include <optional>
#include <system_error>
#include <unordered_map>
#include <variant>

#include "mse/core/fileio.h"
#include "mse/script/blockscript.h"

#include "hostinternal.h"

namespace mse
{
    namespace
    {
        constexpr const char* CallbackNames[] = {"on_create", "on_start", "on_fixed_update", "on_update", "on_collision_begin", "on_collision_end", "on_destroy"};

        bool isNameStart(char c)
        {
            return (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || c == '_';
        }

        bool isNamePart(char c)
        {
            return isNameStart(c) || (c >= '0' && c <= '9');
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

        // The position after the long bracket that opens at `at` with `level`; counts the lines it spans.
        uint64_t skipLongBracket(std::string_view text, uint64_t at, int32_t level, uint32_t& line)
        {
            const std::string close = "]" + std::string(static_cast<uint64_t>(level), '=') + "]";
            uint64_t i = at + static_cast<uint64_t>(level) + 2;
            while(i < text.size() && text.compare(i, close.size(), close) != 0)
            {
                line += text[i] == '\n' ? 1 : 0;
                i++;
            }
            return std::min<uint64_t>(i + close.size(), text.size());
        }

        void skipSpace(std::string_view text, uint64_t& i, uint32_t& line)
        {
            while(i < text.size() && (text[i] == ' ' || text[i] == '\t' || text[i] == '\r' || text[i] == '\n'))
            {
                line += text[i] == '\n' ? 1 : 0;
                i++;
            }
        }

        // True if the registry has a function whose name starts with "<table>.".
        bool isApiTable(std::string_view name)
        {
            for(const ScriptApiFunction& function : getScriptApi())
            {
                const std::string_view full = function.Name;
                if(full.size() > name.size() && full.substr(0, name.size()) == name && full[name.size()] == '.' && full.find(':') == std::string_view::npos)
                {
                    return true;
                }
            }
            return false;
        }

        void addIssue(std::vector<ScriptIssue>& issues, std::string_view file, uint32_t line, std::string message)
        {
            if(issues.size() < MaxScriptIssues)
            {
                issues.push_back(ScriptIssue{std::string(file), line, std::move(message)});
            }
        }

        // The uses of the API's tables in the source, checked against the registry.
        void scanApiUses(std::string_view text, std::string_view name, ScriptContext context, std::vector<ScriptIssue>& issues)
        {
            uint32_t line = 1;
            uint64_t i = 0;
            // the last character that was not white space, a comment or part of the current token
            char before = 0;
            while(i < text.size())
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
                        i = skipLongBracket(text, i + 2, level, line);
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
                    i++;
                    while(i < text.size() && text[i] != c && text[i] != '\n')
                    {
                        // an escaped character, a line break after a backslash included
                        if(text[i] == '\\' && i + 1 < text.size())
                        {
                            i++;
                            line += text[i] == '\n' ? 1 : 0;
                        }
                        i++;
                    }
                    i += i < text.size() && text[i] == c ? 1 : 0;
                    before = c;
                }
                else if(c == '[' && longBracketLevel(text, i) >= 0)
                {
                    i = skipLongBracket(text, i, longBracketLevel(text, i), line);
                    before = ']';
                }
                else if(isNameStart(c))
                {
                    const uint64_t start = i;
                    while(i < text.size() && isNamePart(text[i]))
                    {
                        i++;
                    }
                    const std::string_view table = text.substr(start, i - start);
                    // a name after '.' or ':' is a member of something else, not a global table
                    const bool member = before == '.' || before == ':';
                    before = 'a';
                    if(member || !isApiTable(table))
                    {
                        continue;
                    }
                    uint64_t next = i;
                    uint32_t nextLine = line;
                    skipSpace(text, next, nextLine);
                    if(next >= text.size() || (text[next] != '.' && text[next] != ':') || (text[next] == '.' && next + 1 < text.size() && text[next + 1] == '.'))
                    {
                        continue;
                    }
                    const char separator = text[next];
                    next++;
                    skipSpace(text, next, nextLine);
                    if(next >= text.size() || !isNameStart(text[next]))
                    {
                        continue;
                    }
                    const uint64_t memberStart = next;
                    while(next < text.size() && isNamePart(text[next]))
                    {
                        next++;
                    }
                    const std::string full = std::string(table) + "." + std::string(text.substr(memberStart, next - memberStart));
                    const ScriptApiFunction* function = findScriptApiFunction(full);
                    if(function == nullptr)
                    {
                        addIssue(issues, name, nextLine, std::format("{} is not a function of the script API", full));
                    }
                    else if(separator == ':')
                    {
                        addIssue(issues, name, nextLine, std::format("{} is called with '.', not ':' ({})", full, getScriptApiSignature(*function)));
                    }
                    else if((function->Contexts & getScriptContextBit(context)) == 0)
                    {
                        addIssue(issues, name, nextLine, std::format("{} is not available in the {} context (available in: {})", full, getScriptContextName(context), describeScriptContexts(function->Contexts)));
                    }
                    line = nextLine;
                    i = next;
                }
                else
                {
                    if(c != ' ' && c != '\t' && c != '\r')
                    {
                        before = c;
                    }
                    i++;
                }
            }
        }
    }

    std::string_view getScriptPropertyKindName(ScriptPropertyKind kind)
    {
        switch(kind)
        {
        case ScriptPropertyKind::BOOLEAN:
            return "boolean";
        case ScriptPropertyKind::NUMBER:
            return "number";
        case ScriptPropertyKind::STRING:
            return "string";
        }
        return "number";
    }

    std::span<const char* const> getScriptCallbackNames()
    {
        return CallbackNames;
    }

    bool checkScript(std::string_view text, std::string_view name, ScriptContext context, std::vector<ScriptIssue>& issues)
    {
        const uint64_t before = issues.size();
        if(text.size() > MaxScriptFileBytes)
        {
            addIssue(issues, name, 0, std::format("the script is larger than {} bytes", MaxScriptFileBytes));
            return false;
        }
        // Compiled, never run: a function that wraps the text is made and dropped.
        ScriptHostOptions options;
        options.Context = context;
        options.Limits.MemoryBytes = 16ull << 20;
        const std::unique_ptr<ScriptHost> host = ScriptHost::Create(options);
        if(host == nullptr)
        {
            addIssue(issues, name, 0, "the script could not be checked: no script state");
            return false;
        }
        ScriptError error;
        if(!compileScriptText(*host, text, name, error))
        {
            addIssue(issues, name, error.Line, error.Message);
            return false;
        }
        scanApiUses(text, name, context, issues);
        return issues.size() == before;
    }

    bool checkScriptFile(const std::filesystem::path& path, ScriptContext context, std::vector<ScriptIssue>& issues)
    {
        const std::string name = path.filename().generic_string();
        std::error_code code;
        const uint64_t size = std::filesystem::file_size(path, code);
        if(code)
        {
            addIssue(issues, name, 0, "the script file cannot be read");
            return false;
        }
        if(size > MaxScriptFileBytes)
        {
            addIssue(issues, name, 0, std::format("the script file is larger than {} bytes", MaxScriptFileBytes));
            return false;
        }
        const std::optional<std::string> text = readTextFile(path);
        if(!text.has_value())
        {
            addIssue(issues, name, 0, "the script file cannot be read");
            return false;
        }
        return checkScript(*text, name, context, issues);
    }

    bool describeScript(const std::filesystem::path& relativePath, const std::filesystem::path& projectDirectory, const ScriptLimits& limits, ScriptDescription& description, ScriptError& error, const std::filesystem::path& fence)
    {
        description = ScriptDescription();
        ScriptHostOptions options;
        options.Context = ScriptContext::RUN;
        options.Limits = limits;
        // never the wall clock: what a file declares must not depend on the machine
        options.Limits.WallSeconds = 0.0;
        options.ProjectDirectory = projectDirectory;
        if(!fence.empty())
        {
            options.Files = std::make_shared<DirectoryFileSource>(projectDirectory, true, fence);
        }
        const std::unique_ptr<ScriptHost> host = ScriptHost::Create(options);
        if(host == nullptr)
        {
            error = ScriptError();
            error.Kind = ScriptErrorKind::LOAD;
            error.Script = relativePath.generic_string();
            error.Message = "no script state could be created";
            return false;
        }
        ScriptRef classTable;
        std::string relativeName;
        if(!loadScriptClass(*host, relativePath, classTable, relativeName, error))
        {
            return false;
        }
        if(!describeScriptClass(*host, classTable, description, error))
        {
            description = ScriptDescription();
            error.Script = relativeName;
            return false;
        }
        return true;
    }

    std::vector<SceneIssue> checkSceneScripts(const Scene& scene, const std::filesystem::path& projectDirectory, const ScriptLimits& limits, const std::filesystem::path& fence)
    {
        struct Checked
        {
            bool Loaded = false;
            ScriptDescription Description;
            std::string Message;
        };
        std::vector<SceneIssue> issues;
        std::unordered_map<std::string, Checked> files;
        const auto add = [&issues](IssueSeverity severity, const Uuid& entity, const char* field, std::string message)
        {
            if(issues.size() < MaxSceneIssues)
            {
                issues.push_back({severity, entity, "Script", field, std::move(message)});
            }
        };
        for(const Entity entity : scene.GetEntitiesInOrder())
        {
            const BlockComponent* block = scene.TryGet<BlockComponent>(entity);
            if(block != nullptr && block->Kind == BlockKind::SCRIPT && (!block->ScriptCode.empty() || !block->ScriptAsset.empty()) && (block->ScriptCode.empty() || block->ScriptAsset.empty()))
            {
                std::string blockError;
                if(!checkBlockScript(block->ScriptCode, block->ScriptAsset, scene.GetName(entity), projectDirectory, limits, blockError, fence))
                {
                    if(issues.size() < MaxSceneIssues)
                    {
                        const char* field = !block->ScriptAsset.empty() ? "script_asset" : "script_code";
                        issues.push_back({IssueSeverity::ERROR, scene.GetId(entity), "Block", field, std::move(blockError)});
                    }
                }
            }
            const ScriptComponent* script = scene.TryGet<ScriptComponent>(entity);
            if(script == nullptr || !script->Enabled)
            {
                continue;
            }
            const Uuid& id = scene.GetId(entity);
            if(script->Asset.empty())
            {
                add(IssueSeverity::WARNING, id, "asset", std::format("the script of '{}' names no file: it does nothing", scene.GetName(entity)));
                continue;
            }
            auto found = files.find(script->Asset);
            if(found == files.end())
            {
                Checked checked;
                ScriptError error;
                checked.Loaded = describeScript(std::filesystem::path(script->Asset), projectDirectory, limits, checked.Description, error, fence);
                if(!checked.Loaded)
                {
                    if(error.Script.empty())
                    {
                        error.Script = script->Asset;
                    }
                    checked.Message = formatScriptError(error);
                }
                found = files.emplace(script->Asset, std::move(checked)).first;
            }
            const Checked& checked = found->second;
            if(!checked.Loaded)
            {
                add(IssueSeverity::ERROR, id, "asset", checked.Message);
                continue;
            }
            for(const Property& field : script->Fields)
            {
                const ScriptPropertyKind given = std::holds_alternative<bool>(field.Value) ? ScriptPropertyKind::BOOLEAN : (std::holds_alternative<double>(field.Value) ? ScriptPropertyKind::NUMBER : ScriptPropertyKind::STRING);
                for(const ScriptProperty& property : checked.Description.Properties)
                {
                    if(property.Name == field.Name && property.Kind != given)
                    {
                        add(IssueSeverity::ERROR, id, "fields", std::format("field '{}' is a {}, but the script {} declares the property as a {}", field.Name, getScriptPropertyKindName(given), script->Asset, getScriptPropertyKindName(property.Kind)));
                    }
                }
            }
        }
        return issues;
    }
}
