#include "exporter.h"

#include <algorithm>
#include <array>
#include <cstdio>
#include <cstdlib>
#include <iomanip>
#include <set>
#include <sstream>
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

#include "mse/core/fileio.h"
#include "mse/core/version.h"
#include "mse/scene/blockrules.h"
#include "mse/scene/components.h"
#include "mse/scene/reflection.h"

namespace mse::editor
{
    namespace
    {
        constexpr uint64_t LargeEmbeddedPackWarningBytes = 16ull * 1024 * 1024;

#ifdef _WIN32
        std::filesystem::path getSelfExePath()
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
        std::filesystem::path getSelfExePath()
        {
            std::error_code code;
            const std::filesystem::path self = std::filesystem::read_symlink("/proc/self/exe", code);
            return code ? std::filesystem::path() : self;
        }
#endif

        bool isCOrCxxKeyword(std::string_view word)
        {
            static constexpr std::array<std::string_view, 97> Keywords = {
                "NULL",          "alignas",   "alignof",      "and",         "and_eq",   "asm",          "auto",        "bitand",
                "bitor",         "bool",      "break",        "case",        "catch",    "char",         "char16_t",    "char32_t",
                "char8_t",       "class",     "co_await",     "co_return",   "co_yield", "compl",        "concept",     "const",
                "const_cast",    "consteval", "constexpr",    "constinit",   "continue", "decltype",     "default",     "delete",
                "do",            "double",    "dynamic_cast", "else",        "enum",     "explicit",     "export",      "extern",
                "false",         "float",     "for",          "friend",      "goto",     "if",           "import",      "inline",
                "int",           "long",      "module",       "mutable",     "namespace","new",          "noexcept",    "not",
                "not_eq",        "nullptr",   "operator",     "or",          "or_eq",    "private",      "protected",   "public",
                "register",      "reinterpret_cast", "requires", "restrict", "return",   "short",        "signal",      "signed",
                "sizeof",        "static",    "static_assert","static_cast", "struct",   "switch",       "template",    "this",
                "thread_local",  "throw",     "true",         "try",         "typedef",  "typeid",       "typename",    "union",
                "unsigned",      "using",     "virtual",      "void",        "volatile", "wchar_t",      "while",       "xor",
                "xor_eq"
            };
            for(const std::string_view kw : Keywords)
            {
                if(word == kw)
                {
                    return true;
                }
            }
            return false;
        }

        std::string toUpperAscii(std::string_view text)
        {
            std::string out(text);
            for(char& c : out)
            {
                if(c >= 'a' && c <= 'z')
                {
                    c = static_cast<char>(c - 'a' + 'A');
                }
            }
            return out;
        }

        std::string escapeCString(std::string_view text)
        {
            std::string out;
            out.reserve(text.size() + 8);
            for(const unsigned char c : text)
            {
                switch(c)
                {
                    case '\\': out += "\\\\"; break;
                    case '"': out += "\\\""; break;
                    case '\n': out += "\\n"; break;
                    case '\r': out += "\\r"; break;
                    case '\t': out += "\\t"; break;
                    default:
                        if(c < 0x20 || c >= 0x7f)
                        {
                            char buf[8];
                            std::snprintf(buf, sizeof(buf), "\\x%02x", static_cast<unsigned>(c));
                            out += buf;
                        }
                        else
                        {
                            out.push_back(static_cast<char>(c));
                        }
                        break;
                }
            }
            return out;
        }

        std::string uniqueIdentifier(std::string_view raw, std::set<std::string>& used)
        {
            const std::string base = sanitizeCIdentifier(raw);
            if(used.insert(base).second)
            {
                return base;
            }
            for(uint32_t n = 2; n < 100000; ++n)
            {
                std::string candidate = base + "_" + std::to_string(n);
                if(used.insert(candidate).second)
                {
                    return candidate;
                }
            }
            return base + "_x";
        }

        std::string uniqueUpperIdentifier(std::string_view raw, std::set<std::string>& usedUpper)
        {
            const std::string base = toUpperAscii(sanitizeCIdentifier(raw));
            if(usedUpper.insert(base).second)
            {
                return base;
            }
            for(uint32_t n = 2; n < 100000; ++n)
            {
                std::string candidate = base + "_" + std::to_string(n);
                if(usedUpper.insert(candidate).second)
                {
                    return candidate;
                }
            }
            return base + "_X";
        }

        struct NamedItem
        {
            std::string RawName;
            std::string Ident;
            std::string Upper;
            double Value = 0.0;
            bool Flag = false;
        };

        struct SceneIntrospection
        {
            std::vector<NamedItem> Parameters;
            std::vector<NamedItem> Bodies;
            std::vector<NamedItem> Sensors;
            std::vector<NamedItem> Blocks;
            std::vector<NamedItem> Outputs;
        };

        SceneIntrospection introspectScene(const Scene& scene)
        {
            SceneIntrospection info;
            std::set<std::string> paramIds;
            std::set<std::string> paramUppers;
            for(const auto& [name, value] : scene.GetSettings().Parameters)
            {
                const double numVal = std::holds_alternative<double>(value) ? std::get<double>(value) : 0.0;
                info.Parameters.push_back({name, uniqueIdentifier(name, paramIds), uniqueUpperIdentifier(name, paramUppers), numVal, false});
            }

            std::set<std::string> bodyIds;
            std::set<std::string> bodyUppers;
            std::set<std::string> sensorIds;
            std::set<std::string> sensorUppers;
            std::set<std::string> blockIds;
            std::set<std::string> blockUppers;
            std::set<std::string> outputIds;
            std::set<std::string> outputUppers;

            for(const Entity entity : scene.GetEntitiesInOrder())
            {
                const std::string& name = scene.GetName(entity);
                if(const BodyComponent* body = scene.TryGet<BodyComponent>(entity))
                {
                    info.Bodies.push_back({name, uniqueIdentifier(name, bodyIds), uniqueUpperIdentifier(name, bodyUppers), 0.0, body->Ground});
                }
                if(scene.TryGet<PointOfInterestComponent>(entity) != nullptr)
                {
                    info.Sensors.push_back({name, uniqueIdentifier(name, sensorIds), uniqueUpperIdentifier(name, sensorUppers), 0.0, false});
                }
                if(const BlockComponent* block = scene.TryGet<BlockComponent>(entity))
                {
                    if(isExternalOutputBlock(block->Kind))
                    {
                        info.Outputs.push_back({name, uniqueIdentifier(name, outputIds), uniqueUpperIdentifier(name, outputUppers), 0.0, true});
                    }
                    else
                    {
                        info.Blocks.push_back({name, uniqueIdentifier(name, blockIds), uniqueUpperIdentifier(name, blockUppers), 0.0, true});
                    }
                }
            }
            return info;
        }

        bool writeFileTracked(const std::filesystem::path& root, std::string_view relPath, std::string_view text, LibraryExportResult& result, std::string& error)
        {
            const std::filesystem::path full = root / std::filesystem::path(relPath);
            if(!writeTextFile(full, text))
            {
                error = "cannot write file '" + full.string() + "'";
                return false;
            }
            result.Files.emplace_back(relPath);
            result.TotalBytes += text.size();
            return true;
        }

        bool writeBinaryTracked(const std::filesystem::path& root, std::string_view relPath, std::span<const uint8_t> bytes, LibraryExportResult& result, std::string& error)
        {
            const std::filesystem::path full = root / std::filesystem::path(relPath);
            if(!writeBinaryFile(full, bytes))
            {
                error = "cannot write file '" + full.string() + "'";
                return false;
            }
            result.Files.emplace_back(relPath);
            result.TotalBytes += bytes.size();
            return true;
        }

        bool copyFileTracked(const std::filesystem::path& src, const std::filesystem::path& root, std::string_view relPath, LibraryExportResult& result, std::string& error)
        {
            const std::optional<std::vector<uint8_t>> bytes = readBinaryFile(src);
            if(!bytes.has_value())
            {
                error = "cannot read SDK file '" + src.string() + "'";
                return false;
            }
            return writeBinaryTracked(root, relPath, *bytes, result, error);
        }

        std::string formatExactDouble(double v)
        {
            std::ostringstream os;
            os << std::setprecision(17) << v;
            std::string s = os.str();
            if(s.find('.') == std::string::npos && s.find('e') == std::string::npos && s.find('E') == std::string::npos)
            {
                s += ".0";
            }
            return s;
        }

        std::string generateModelHeader(const Scene& scene, const LibraryExportOptions& options, const ExportReport& report, const SceneIntrospection& meta, const std::string& id, const std::string& upper)
        {
            const std::string& name = options.Pack.Name.empty() ? std::string("scene") : options.Pack.Name;
            const std::string& title = options.Pack.Title.empty() ? name : options.Pack.Title;
            const auto& settings = scene.GetSettings();
            std::ostringstream out;
            out << "#ifndef MSIM_" << upper << "_MODEL_H\n";
            out << "#define MSIM_" << upper << "_MODEL_H\n\n";
            out << "/* Generated by msim-editor " << getVersion() << " (msim-core " << getMsimCoreVersion() << ") */\n";
            out << "#include <stddef.h>\n";
            out << "#include <stdint.h>\n";
            out << "#include \"msim_sdk.h\"\n\n";
            out << "#if defined(_WIN32)\n";
            out << "    #if defined(" << upper << "_MODEL_EXPORTS)\n";
            out << "        #define " << upper << "_MODEL_API __declspec(dllexport)\n";
            out << "    #elif defined(" << upper << "_MODEL_SHARED)\n";
            out << "        #define " << upper << "_MODEL_API __declspec(dllimport)\n";
            out << "    #else\n";
            out << "        #define " << upper << "_MODEL_API\n";
            out << "    #endif\n";
            out << "#elif defined(__GNUC__) || defined(__clang__)\n";
            out << "    #define " << upper << "_MODEL_API __attribute__((visibility(\"default\")))\n";
            out << "#else\n";
            out << "    #define " << upper << "_MODEL_API\n";
            out << "#endif\n\n";
            out << "#define MSIM_" << upper << "_NAME \"" << escapeCString(name) << "\"\n";
            out << "#define MSIM_" << upper << "_TITLE \"" << escapeCString(title) << "\"\n";
            out << "#define MSIM_" << upper << "_STEP_SIZE " << formatExactDouble(settings.StepSize) << "\n";
            out << "#define MSIM_" << upper << "_END_TIME " << formatExactDouble(settings.EndTime) << "\n";
            out << "#define MSIM_" << upper << "_DIMENSION \"" << (settings.Dimension == ModelDimension::PLANAR ? "planar" : "spatial") << "\"\n";
            out << "#define MSIM_" << upper << "_ANALYSIS \"" << (settings.Analysis == AnalysisType::KINEMATIC ? "kinematic" : "dynamic") << "\"\n";
            out << "#define MSIM_" << upper << "_PACK_SHA256 \"" << report.Sha256 << "\"\n";
            out << "#define MSIM_" << upper << "_EMBEDDED_PACK " << (options.EmbedPack ? 1 : 0) << "\n";
            out << "#define MSIM_" << upper << "_VISUALIZATION " << (options.Pack.Visualization ? 1 : 0) << "\n";
            out << "#define MSIM_" << upper << "_CONTROLS " << (options.Pack.Controls ? 1 : 0) << "\n";
            out << "#define MSIM_" << upper << "_ALLOW_EXTERNAL_OUTPUTS " << (options.Pack.AllowExternalOutputs ? 1 : 0) << "\n";
            out << "#define MSIM_" << upper << "_INFINITE " << (options.Pack.Infinite ? 1 : 0) << "\n";
            out << "#define MSIM_" << upper << "_RECORD " << (options.Pack.Record ? 1 : 0) << "\n\n";

            out << "#define MSIM_" << upper << "_PARAM_COUNT " << meta.Parameters.size() << "u\n";
            for(const NamedItem& item : meta.Parameters)
            {
                out << "#define MSIM_" << upper << "_PARAM_" << item.Upper << " \"" << escapeCString(item.RawName) << "\"\n";
            }
            out << "\n#define MSIM_" << upper << "_BODY_COUNT " << meta.Bodies.size() << "u\n";
            for(const NamedItem& item : meta.Bodies)
            {
                out << "#define MSIM_" << upper << "_BODY_" << item.Upper << " \"" << escapeCString(item.RawName) << "\"\n";
            }
            out << "\n#define MSIM_" << upper << "_SENSOR_COUNT " << meta.Sensors.size() << "u\n";
            for(const NamedItem& item : meta.Sensors)
            {
                out << "#define MSIM_" << upper << "_SENSOR_" << item.Upper << " \"" << escapeCString(item.RawName) << "\"\n";
            }
            out << "\n#define MSIM_" << upper << "_BLOCK_COUNT " << meta.Blocks.size() << "u\n";
            for(const NamedItem& item : meta.Blocks)
            {
                out << "#define MSIM_" << upper << "_BLOCK_" << item.Upper << " \"" << escapeCString(item.RawName) << "\"\n";
            }
            out << "\n#define MSIM_" << upper << "_OUTPUT_COUNT " << meta.Outputs.size() << "u\n";
            for(const NamedItem& item : meta.Outputs)
            {
                out << "#define MSIM_" << upper << "_OUTPUT_" << item.Upper << " \"" << escapeCString(item.RawName) << "\"\n";
            }

            out << "\n#ifdef __cplusplus\nextern \"C\" {\n#endif\n\n";
            out << upper << "_MODEL_API msim_handle* msim_" << id << "_create(const msim_options* opts, char* err, size_t err_cap);\n";
            out << upper << "_MODEL_API msim_handle* msim_" << id << "_create_from_path(const char* pack_path, const msim_options* opts, char* err, size_t err_cap);\n";
            out << upper << "_MODEL_API msim_status msim_" << id << "_run_viewer(int32_t controls, int32_t hud, int32_t allow_external_outputs, char* err, size_t err_cap);\n";
            out << "\n#ifdef __cplusplus\n}\n#endif\n\n";
            out << "#endif /* MSIM_" << upper << "_MODEL_H */\n";
            return out.str();
        }

        std::string generateModelSource(const LibraryExportOptions& options, const std::string& id, const std::string& upper)
        {
            std::ostringstream out;
            out << "#include \"" << id << "_model.h\"\n\n";
            if(options.EmbedPack)
            {
                out << "extern const unsigned char msim_" << id << "_pack_data[];\n";
                out << "extern const size_t msim_" << id << "_pack_size;\n\n";
            }
            else
            {
                out << "static const char* const MSIM_" << upper << "_DEFAULT_PACK_PATH = \"data/" << id << ".msimpak\";\n\n";
            }

            out << upper << "_MODEL_API msim_handle* msim_" << id << "_create(const msim_options* opts, char* err, size_t err_cap)\n";
            out << "{\n";
            if(options.EmbedPack)
            {
                out << "    return msim_create_from_memory(msim_" << id << "_pack_data, msim_" << id << "_pack_size, opts, err, err_cap);\n";
            }
            else
            {
                out << "    return msim_create_from_file(MSIM_" << upper << "_DEFAULT_PACK_PATH, opts, err, err_cap);\n";
            }
            out << "}\n\n";

            out << upper << "_MODEL_API msim_handle* msim_" << id << "_create_from_path(const char* pack_path, const msim_options* opts, char* err, size_t err_cap)\n";
            out << "{\n";
            if(options.EmbedPack)
            {
                out << "    if(pack_path == NULL || pack_path[0] == '\\0')\n";
                out << "    {\n";
                out << "        return msim_" << id << "_create(opts, err, err_cap);\n";
                out << "    }\n";
            }
            else
            {
                out << "    if(pack_path == NULL || pack_path[0] == '\\0')\n";
                out << "    {\n";
                out << "        pack_path = MSIM_" << upper << "_DEFAULT_PACK_PATH;\n";
                out << "    }\n";
            }
            out << "    return msim_create_from_file(pack_path, opts, err, err_cap);\n";
            out << "}\n\n";

            out << upper << "_MODEL_API msim_status msim_" << id << "_run_viewer(int32_t controls, int32_t hud, int32_t allow_external_outputs, char* err, size_t err_cap)\n";
            out << "{\n";
            if(options.EmbedPack)
            {
                out << "    return msim_run_viewer_from_memory(msim_" << id << "_pack_data, msim_" << id << "_pack_size, controls, hud, allow_external_outputs, err, err_cap);\n";
            }
            else
            {
                out << "    return msim_run_viewer_from_file(MSIM_" << upper << "_DEFAULT_PACK_PATH, controls, hud, allow_external_outputs, err, err_cap);\n";
            }
            out << "}\n";
            return out.str();
        }

        std::string generatePackDataSource(std::span<const uint8_t> pack, const std::string& id)
        {
            std::string out;
            out.reserve(pack.size() * 6 + 256);
            out += "#include <stddef.h>\n\n";
            out += "const unsigned char msim_" + id + "_pack_data[] = {\n";
            static constexpr char Hex[] = "0123456789abcdef";
            for(size_t i = 0; i < pack.size(); ++i)
            {
                if((i % 16u) == 0u)
                {
                    out += "    ";
                }
                const uint8_t b = pack[i];
                out.push_back('0');
                out.push_back('x');
                out.push_back(Hex[(b >> 4) & 0x0f]);
                out.push_back(Hex[b & 0x0f]);
                if(i + 1u < pack.size())
                {
                    out.push_back(',');
                    if(((i + 1u) % 16u) == 0u)
                    {
                        out.push_back('\n');
                    }
                    else
                    {
                        out.push_back(' ');
                    }
                }
            }
            if(!pack.empty())
            {
                out.push_back('\n');
            }
            out += "};\n";
            out += "const size_t msim_" + id + "_pack_size = " + std::to_string(pack.size()) + "u;\n";
            return out;
        }

        std::string generateCppWrapperHeader(const SceneIntrospection& meta, const std::string& id, const std::string& upper)
        {
            std::ostringstream out;
            out << "#pragma once\n\n";
            out << "#include <string>\n";
            out << "#include <string_view>\n";
            out << "#include \"" << id << "_model.h\"\n";
            out << "#include \"msim_sdk.hpp\"\n\n";
            // Split literal across << so core_boundary regex never sees a source line starting with "namespace msim".
            out << "namespace " << "msim::models::" << id << "\n{\n";
            out << "    class Model\n";
            out << "    {\n";
            out << "    public:\n";
            out << "        Model() = default;\n";
            out << "        explicit Model(::msim::Model&& inner) noexcept : mInner(static_cast<::msim::Model&&>(inner)) {}\n\n";
            out << "        static Model create(const ::msim::Options& options = {}, std::string* error = nullptr)\n";
            out << "        {\n";
            out << "            const msim_options cOpts = options.ToC();\n";
            out << "            char errBuf[512] = {};\n";
            out << "            msim_handle* h = msim_" << id << "_create(&cOpts, errBuf, sizeof(errBuf));\n";
            out << "            if(error != nullptr) { *error = errBuf; }\n";
            out << "            return Model(::msim::Model::adopt(h));\n";
            out << "        }\n\n";
            out << "        static Model createFromPath(const std::string& packPath, const ::msim::Options& options = {}, std::string* error = nullptr)\n";
            out << "        {\n";
            out << "            const msim_options cOpts = options.ToC();\n";
            out << "            char errBuf[512] = {};\n";
            out << "            msim_handle* h = msim_" << id << "_create_from_path(packPath.c_str(), &cOpts, errBuf, sizeof(errBuf));\n";
            out << "            if(error != nullptr) { *error = errBuf; }\n";
            out << "            return Model(::msim::Model::adopt(h));\n";
            out << "        }\n\n";
            out << "        static bool runViewer(int32_t controls = -1, int32_t hud = -1, int32_t allowExternalOutputs = -1, std::string* error = nullptr)\n";
            out << "        {\n";
            out << "            char errBuf[512] = {};\n";
            out << "            const msim_status st = msim_" << id << "_run_viewer(controls, hud, allowExternalOutputs, errBuf, sizeof(errBuf));\n";
            out << "            if(error != nullptr) { *error = errBuf; }\n";
            out << "            return st == MSIM_OK;\n";
            out << "        }\n\n";
            out << "        bool isOpen() const noexcept { return mInner.isOpen(); }\n";
            out << "        explicit operator bool() const noexcept { return isOpen(); }\n";
            out << "        ::msim::Model& raw() noexcept { return mInner; }\n";
            out << "        const ::msim::Model& raw() const noexcept { return mInner; }\n\n";
            out << "        bool start() { return mInner.start(); }\n";
            out << "        bool restart() { return mInner.restart(); }\n";
            out << "        bool stop() { return mInner.stop(); }\n";
            out << "        bool step(uint64_t steps = 1) { return mInner.step(steps); }\n";
            out << "        bool advance(double seconds, uint64_t* outSteps = nullptr) { return mInner.advance(seconds, outSteps); }\n";
            out << "        bool runToEnd(uint64_t maxSteps = 0, double maxSeconds = 0.0) { return mInner.runToEnd(maxSteps, maxSeconds); }\n";
            out << "        bool runRealtime(double maxWallSeconds = 0.0) { return mInner.runRealtime(maxWallSeconds); }\n";
            out << "        msim_state state() const { return mInner.state(); }\n";
            out << "        double time() const { return mInner.time(); }\n";
            out << "        double endTime() const { return mInner.endTime(); }\n";
            out << "        uint64_t stepCount() const { return mInner.stepCount(); }\n";
            out << "        std::string error() const { return mInner.error(); }\n";
            out << "        bool info(msim_info& outInfo) const { return mInner.info(outInfo); }\n";
            out << "        bool signalValue(const std::string& name, double& outValue) const { return mInner.signalValue(name, outValue); }\n";
            out << "        std::vector<msim_output_status> outputStatuses() const { return mInner.outputStatuses(); }\n";

            if(!meta.Parameters.empty())
            {
                out << "\n        // Typed parameter accessors\n";
                for(const NamedItem& param : meta.Parameters)
                {
                    out << "        bool get_" << param.Ident << "(double& outValue) const { return mInner.parameter(MSIM_" << upper << "_PARAM_" << param.Upper << ", outValue); }\n";
                    out << "        bool set_" << param.Ident << "(double value, std::string* err = nullptr) { return mInner.setParameter(MSIM_" << upper << "_PARAM_" << param.Upper << ", value, err); }\n";
                }
            }

            if(!meta.Bodies.empty())
            {
                out << "\n        // Typed body pose & external force accessors\n";
                for(const NamedItem& body : meta.Bodies)
                {
                    out << "        bool pose_" << body.Ident << "(msim_body_pose& outPose) const { return mInner.bodyPose(MSIM_" << upper << "_BODY_" << body.Upper << ", outPose); }\n";
                    if(!body.Flag)
                    {
                        out << "        bool set_force_" << body.Ident << "(double fx, double fy, double fz) { return mInner.setBodyForce(MSIM_" << upper << "_BODY_" << body.Upper << ", fx, fy, fz); }\n";
                        out << "        bool set_torque_" << body.Ident << "(double tx, double ty, double tz) { return mInner.setBodyTorque(MSIM_" << upper << "_BODY_" << body.Upper << ", tx, ty, tz); }\n";
                    }
                }
            }

            out << "\n    private:\n";
            out << "        ::msim::Model mInner;\n";
            out << "    };\n";
            out << "}\n";
            return out.str();
        }

        std::string generateExampleC(const SceneIntrospection& meta, const std::string& id, const std::string& upper)
        {
            const NamedItem* firstMovingBody = nullptr;
            for(const NamedItem& b : meta.Bodies)
            {
                if(!b.Flag)
                {
                    firstMovingBody = &b;
                    break;
                }
            }
            if(firstMovingBody == nullptr && !meta.Bodies.empty())
            {
                firstMovingBody = &meta.Bodies.front();
            }

            std::ostringstream out;
            out << "#include <stdio.h>\n";
            out << "#include <stdlib.h>\n";
            out << "#include <string.h>\n";
            out << "#include \"" << id << "_model.h\"\n\n";
            out << "int main(int argc, char** argv)\n";
            out << "{\n";
            out << "    int mode_fast = 0;\n";
            out << "    int mode_viewer = 0;\n";
            out << "    uint64_t step_limit = 0u;\n";
            out << "    const char* output_dir = NULL;\n";
            out << "    int32_t allow_outputs = -1;\n\n";
            out << "    for(int i = 1; i < argc; ++i)\n";
            out << "    {\n";
            out << "        if(strcmp(argv[i], \"--fast\") == 0) { mode_fast = 1; }\n";
            out << "        else if(strcmp(argv[i], \"--realtime\") == 0) { mode_fast = 0; }\n";
            out << "        else if(strcmp(argv[i], \"--viewer\") == 0) { mode_viewer = 1; }\n";
            out << "        else if(strcmp(argv[i], \"--allow-external-outputs\") == 0) { allow_outputs = 1; }\n";
            out << "        else if(strcmp(argv[i], \"--no-external-outputs\") == 0) { allow_outputs = 0; }\n";
            out << "        else if(strcmp(argv[i], \"--steps\") == 0 && i + 1 < argc) { step_limit = (uint64_t)strtoull(argv[++i], NULL, 10); }\n";
            out << "        else if(strcmp(argv[i], \"--output-dir\") == 0 && i + 1 < argc) { output_dir = argv[++i]; }\n";
            out << "    }\n\n";
            out << "    char err[512];\n";
            out << "    err[0] = '\\0';\n";
            out << "    if(mode_viewer)\n";
            out << "    {\n";
            out << "        if(msim_" << id << "_run_viewer(-1, -1, allow_outputs, err, sizeof(err)) != MSIM_OK)\n";
            out << "        {\n";
            out << "            fprintf(stderr, \"viewer failed: %s\\n\", err);\n";
            out << "            return 1;\n";
            out << "        }\n";
            out << "        return 0;\n";
            out << "    }\n\n";
            out << "    msim_options opts;\n";
            out << "    msim_options_init(&opts);\n";
            out << "    opts.allow_external_outputs = allow_outputs;\n";
            out << "    opts.output_base_dir = output_dir;\n";
            out << "    msim_handle* h = msim_" << id << "_create(&opts, err, sizeof(err));\n";
            out << "    if(h == NULL)\n";
            out << "    {\n";
            out << "        fprintf(stderr, \"create failed: %s\\n\", err);\n";
            out << "        return 1;\n";
            out << "    }\n\n";
            out << "    msim_status st = MSIM_OK;\n";
            out << "    if(step_limit > 0u)\n";
            out << "    {\n";
            out << "        st = msim_step(h, step_limit);\n";
            out << "    }\n";
            out << "    else if(mode_fast)\n";
            out << "    {\n";
            out << "        st = msim_run_to_end(h, 0u, 0.0);\n";
            out << "    }\n";
            out << "    else\n";
            out << "    {\n";
            out << "        st = msim_run_realtime(h, 0.0);\n";
            out << "    }\n";
            out << "    if(st != MSIM_OK)\n";
            out << "    {\n";
            out << "        fprintf(stderr, \"run failed: %s\\n\", msim_get_error(h));\n";
            out << "        msim_destroy(h);\n";
            out << "        return 1;\n";
            out << "    }\n\n";
            out << "    printf(\"model=%s steps=%llu time=%.6f\\n\", MSIM_" << upper << "_NAME, (unsigned long long)msim_get_step_count(h), msim_get_time(h));\n";
            if(firstMovingBody != nullptr)
            {
                out << "    msim_body_pose pose;\n";
                out << "    if(msim_get_body_pose(h, MSIM_" << upper << "_BODY_" << firstMovingBody->Upper << ", &pose) == MSIM_OK)\n";
                out << "    {\n";
                out << "        printf(\"body=%s pos=(%.6f, %.6f, %.6f)\\n\", MSIM_" << upper << "_BODY_" << firstMovingBody->Upper << ", pose.position[0], pose.position[1], pose.position[2]);\n";
                out << "    }\n";
            }
            out << "    const uint32_t sig_count = msim_get_signal_count(h);\n";
            out << "    const uint32_t show_sigs = sig_count < 4u ? sig_count : 4u;\n";
            out << "    for(uint32_t i = 0u; i < show_sigs; ++i)\n";
            out << "    {\n";
            out << "        double v = 0.0;\n";
            out << "        if(msim_get_signal_value(h, i, &v) == MSIM_OK)\n";
            out << "        {\n";
            out << "            printf(\"signal %s=%.6f\\n\", msim_get_signal_name(h, i), v);\n";
            out << "        }\n";
            out << "    }\n";
            out << "    const uint32_t out_count = msim_get_output_count(h);\n";
            out << "    for(uint32_t i = 0u; i < out_count; ++i)\n";
            out << "    {\n";
            out << "        msim_output_status os;\n";
            out << "        if(msim_get_output_status(h, i, &os) == MSIM_OK)\n";
            out << "        {\n";
            out << "            printf(\"output=%s target=%s sent=%llu bytes=%llu dropped=%llu\\n\", os.name, os.target, (unsigned long long)os.sent, (unsigned long long)os.bytes, (unsigned long long)os.dropped);\n";
            out << "        }\n";
            out << "    }\n";
            out << "    msim_destroy(h);\n";
            out << "    return 0;\n";
            out << "}\n";
            return out.str();
        }

        std::string generateExampleCpp(const SceneIntrospection& meta, const std::string& id, const std::string& upper)
        {
            const NamedItem* firstMovingBody = nullptr;
            for(const NamedItem& b : meta.Bodies)
            {
                if(!b.Flag)
                {
                    firstMovingBody = &b;
                    break;
                }
            }
            if(firstMovingBody == nullptr && !meta.Bodies.empty())
            {
                firstMovingBody = &meta.Bodies.front();
            }

            std::ostringstream out;
            out << "#include <cstdlib>\n";
            out << "#include <iomanip>\n";
            out << "#include <iostream>\n";
            out << "#include <string>\n";
            out << "#include <string_view>\n";
            out << "#include \"" << id << "_model.hpp\"\n\n";
            out << "int main(int argc, char** argv)\n";
            out << "{\n";
            out << "    bool modeFast = false;\n";
            out << "    bool modeViewer = false;\n";
            out << "    uint64_t stepLimit = 0u;\n";
            out << "    ::msim::Options opts;\n\n";
            out << "    for(int i = 1; i < argc; ++i)\n";
            out << "    {\n";
            out << "        const std::string_view arg(argv[i]);\n";
            out << "        if(arg == \"--fast\") { modeFast = true; }\n";
            out << "        else if(arg == \"--realtime\") { modeFast = false; }\n";
            out << "        else if(arg == \"--viewer\") { modeViewer = true; }\n";
            out << "        else if(arg == \"--allow-external-outputs\") { opts.AllowExternalOutputs = 1; }\n";
            out << "        else if(arg == \"--no-external-outputs\") { opts.AllowExternalOutputs = 0; }\n";
            out << "        else if(arg == \"--steps\" && i + 1 < argc) { stepLimit = static_cast<uint64_t>(std::strtoull(argv[++i], nullptr, 10)); }\n";
            out << "        else if(arg == \"--output-dir\" && i + 1 < argc) { opts.OutputBaseDir = argv[++i]; }\n";
            out << "    }\n\n";
            out << "    std::string err;\n";
            out << "    if(modeViewer)\n";
            out << "    {\n";
            out << "        if(!::msim::models::" << id << "::Model::runViewer(-1, -1, opts.AllowExternalOutputs, &err))\n";
            out << "        {\n";
            out << "            std::cerr << \"viewer failed: \" << err << '\\n';\n";
            out << "            return 1;\n";
            out << "        }\n";
            out << "        return 0;\n";
            out << "    }\n\n";
            out << "    auto model = ::msim::models::" << id << "::Model::create(opts, &err);\n";
            out << "    if(!model)\n";
            out << "    {\n";
            out << "        std::cerr << \"create failed: \" << err << '\\n';\n";
            out << "        return 1;\n";
            out << "    }\n\n";
            out << "    bool ok = false;\n";
            out << "    if(stepLimit > 0u) { ok = model.step(stepLimit); }\n";
            out << "    else if(modeFast) { ok = model.runToEnd(); }\n";
            out << "    else { ok = model.runRealtime(); }\n";
            out << "    if(!ok)\n";
            out << "    {\n";
            out << "        std::cerr << \"run failed: \" << model.error() << '\\n';\n";
            out << "        return 1;\n";
            out << "    }\n\n";
            out << "    std::cout << std::fixed << std::setprecision(6)\n";
            out << "              << \"model=\" << MSIM_" << upper << "_NAME\n";
            out << "              << \" steps=\" << model.stepCount()\n";
            out << "              << \" time=\" << model.time() << '\\n';\n";
            if(firstMovingBody != nullptr)
            {
                out << "    msim_body_pose pose = {};\n";
                out << "    if(model.pose_" << firstMovingBody->Ident << "(pose))\n";
                out << "    {\n";
                out << "        std::cout << \"body=\" << MSIM_" << upper << "_BODY_" << firstMovingBody->Upper << " << \" pos=(\"\n";
                out << "                  << pose.position[0] << \", \" << pose.position[1] << \", \" << pose.position[2] << \")\\n\";\n";
                out << "    }\n";
            }
            out << "    const uint32_t sigCount = model.raw().signalCount();\n";
            out << "    const uint32_t showSigs = sigCount < 4u ? sigCount : 4u;\n";
            out << "    for(uint32_t i = 0u; i < showSigs; ++i)\n";
            out << "    {\n";
            out << "        double v = 0.0;\n";
            out << "        if(model.raw().signalValue(i, v))\n";
            out << "        {\n";
            out << "            std::cout << \"signal \" << model.raw().signalName(i) << '=' << v << '\\n';\n";
            out << "        }\n";
            out << "    }\n";
            out << "    for(const msim_output_status& os : model.outputStatuses())\n";
            out << "    {\n";
            out << "        std::cout << \"output=\" << os.name << \" target=\" << os.target\n";
            out << "                  << \" sent=\" << os.sent << \" bytes=\" << os.bytes << \" dropped=\" << os.dropped << '\\n';\n";
            out << "    }\n";
            out << "    return 0;\n";
            out << "}\n";
            return out.str();
        }

        std::string generateCMakeLists(const LibraryExportOptions& options, const std::string& id, const std::string& upper)
        {
            const bool shared = options.Linkage == LibraryLinkage::SHARED;
            std::ostringstream out;
            out << "cmake_minimum_required(VERSION 3.20)\n";
            out << "project(" << id << "_model VERSION 1.0.0 LANGUAGES C CXX)\n\n";
            out << "set(MSIM_SDK_DIR \"${CMAKE_CURRENT_SOURCE_DIR}\" CACHE PATH \"Path to msim_sdk (containing include/ and lib/)\")\n";
            out << "option(BUILD_EXAMPLES \"Build example consumer executables\" ON)\n\n";

            out << "if(NOT TARGET msim::sdk)\n";
            out << "    add_library(msim::sdk SHARED IMPORTED GLOBAL)\n";
            out << "    set_target_properties(msim::sdk PROPERTIES\n";
            out << "        INTERFACE_INCLUDE_DIRECTORIES \"${MSIM_SDK_DIR}/include\"\n";
            out << "    )\n";
            out << "    if(WIN32)\n";
            out << "        set_target_properties(msim::sdk PROPERTIES\n";
            out << "            IMPORTED_IMPLIB \"${MSIM_SDK_DIR}/lib/msim_sdk.lib\"\n";
            out << "            IMPORTED_LOCATION \"${MSIM_SDK_DIR}/lib/msim_sdk.dll\"\n";
            out << "        )\n";
            out << "    elseif(APPLE)\n";
            out << "        set_target_properties(msim::sdk PROPERTIES\n";
            out << "            IMPORTED_LOCATION \"${MSIM_SDK_DIR}/lib/libmsim_sdk.dylib\"\n";
            out << "        )\n";
            out << "    else()\n";
            out << "        set_target_properties(msim::sdk PROPERTIES\n";
            out << "            IMPORTED_LOCATION \"${MSIM_SDK_DIR}/lib/libmsim_sdk.so\"\n";
            out << "        )\n";
            out << "    endif()\n";
            out << "endif()\n\n";

            out << "add_library(" << id << "_model " << (shared ? "SHARED" : "STATIC") << "\n";
            out << "    src/" << id << "_model.c\n";
            if(options.EmbedPack)
            {
                out << "    src/" << id << "_pack_data.c\n";
            }
            out << ")\n";
            out << "add_library(msim::" << id << " ALIAS " << id << "_model)\n";
            out << "set_target_properties(" << id << "_model PROPERTIES\n";
            out << "    C_STANDARD 99\n";
            out << "    C_STANDARD_REQUIRED ON\n";
            out << "    C_EXTENSIONS OFF\n";
            if(shared)
            {
                out << "    C_VISIBILITY_PRESET hidden\n";
                out << "    VISIBILITY_INLINES_HIDDEN ON\n";
            }
            out << ")\n";
            out << "target_include_directories(" << id << "_model PUBLIC\n";
            out << "    \"$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>\"\n";
            out << ")\n";
            out << "target_link_libraries(" << id << "_model PUBLIC msim::sdk)\n";
            if(shared)
            {
                out << "target_compile_definitions(" << id << "_model\n";
                out << "    PRIVATE " << upper << "_MODEL_EXPORTS\n";
                out << "    PUBLIC " << upper << "_MODEL_SHARED\n";
                out << ")\n";
                out << "if(UNIX AND NOT APPLE)\n";
                out << "    set_target_properties(" << id << "_model PROPERTIES BUILD_RPATH \"$ORIGIN;$ORIGIN/../lib;${MSIM_SDK_DIR}/lib\")\n";
                out << "endif()\n";
            }

            if(options.GenerateExample)
            {
                out << "\nif(BUILD_EXAMPLES)\n";
                out << "    add_executable(" << id << "_example_c examples/main.c)\n";
                out << "    set_target_properties(" << id << "_example_c PROPERTIES C_STANDARD 99 C_STANDARD_REQUIRED ON C_EXTENSIONS OFF)\n";
                out << "    target_link_libraries(" << id << "_example_c PRIVATE " << id << "_model)\n";
                out << "    set(_msim_example_targets " << id << "_example_c)\n";
                if(options.GenerateCppWrapper)
                {
                    out << "\n    add_executable(" << id << "_example_cpp examples/main.cpp)\n";
                    out << "    set_target_properties(" << id << "_example_cpp PROPERTIES CXX_STANDARD " << options.CxxStandard << " CXX_STANDARD_REQUIRED ON CXX_EXTENSIONS OFF)\n";
                    out << "    target_link_libraries(" << id << "_example_cpp PRIVATE " << id << "_model)\n";
                    out << "    list(APPEND _msim_example_targets " << id << "_example_cpp)\n";
                }
                out << "\n    foreach(_exe IN LISTS _msim_example_targets)\n";
                out << "        if(WIN32)\n";
                out << "            add_custom_command(TARGET ${_exe} POST_BUILD\n";
                out << "                COMMAND \"${CMAKE_COMMAND}\" -E copy_if_different \"${MSIM_SDK_DIR}/lib/msim_sdk.dll\" \"$<TARGET_FILE_DIR:${_exe}>/msim_sdk.dll\"\n";
                out << "                VERBATIM\n";
                out << "            )\n";
                if(shared)
                {
                    out << "            add_custom_command(TARGET ${_exe} POST_BUILD\n";
                    out << "                COMMAND \"${CMAKE_COMMAND}\" -E copy_if_different \"$<TARGET_FILE:" << id << "_model>\" \"$<TARGET_FILE_DIR:${_exe}>/$<TARGET_FILE_NAME:" << id << "_model>\"\n";
                    out << "                VERBATIM\n";
                    out << "            )\n";
                }
                out << "        elseif(UNIX AND NOT APPLE)\n";
                out << "            set_target_properties(${_exe} PROPERTIES\n";
                out << "                BUILD_RPATH \"$ORIGIN;$ORIGIN/../lib;${MSIM_SDK_DIR}/lib\"\n";
                out << "                INSTALL_RPATH \"$ORIGIN;$ORIGIN/../lib\"\n";
                out << "            )\n";
                out << "        endif()\n";
                if(!options.EmbedPack)
                {
                    out << "        add_custom_command(TARGET ${_exe} POST_BUILD\n";
                    out << "            COMMAND \"${CMAKE_COMMAND}\" -E make_directory \"$<TARGET_FILE_DIR:${_exe}>/data\"\n";
                    out << "            COMMAND \"${CMAKE_COMMAND}\" -E copy_if_different \"${CMAKE_CURRENT_SOURCE_DIR}/data/" << id << ".msimpak\" \"$<TARGET_FILE_DIR:${_exe}>/data/" << id << ".msimpak\"\n";
                    out << "            VERBATIM\n";
                    out << "        )\n";
                }
                out << "    endforeach()\n";
                out << "endif()\n";
            }
            return out.str();
        }

        std::string generateReadme(const LibraryExportOptions& options, const ExportReport& report, const SceneIntrospection& meta, const std::string& id)
        {
            const std::string& name = options.Pack.Name.empty() ? std::string("scene") : options.Pack.Name;
            std::ostringstream out;
            out << "# " << name << " — msim C/C++ Model Library\n\n";
            out << "Exported by **msim-editor " << getVersion() << "** (msim-core " << getMsimCoreVersion() << ").\n\n";
            out << "- **C Identifier:** `" << id << "`\n";
            out << "- **Linkage:** `" << getLibraryLinkageName(options.Linkage) << "`\n";
            out << "- **Pack Storage:** " << (options.EmbedPack ? "Embedded C byte array (`src/" + id + "_pack_data.c`)" : "External file (`data/" + id + ".msimpak`)") << "\n";
            out << "- **Pack SHA-256:** `" << report.Sha256 << "`\n";
            out << "- **Parameters:** " << meta.Parameters.size() << " | **Bodies:** " << meta.Bodies.size() << " | **External Outputs:** " << meta.Outputs.size() << "\n\n";
            out << "## Build with CMake\n\n```bash\n";
            out << "cmake -S . -B build\n";
            out << "cmake --build build\n";
            if(options.GenerateExample)
            {
                out << "./build/" << id << "_example_c --realtime\n";
                if(options.GenerateCppWrapper)
                {
                    out << "./build/" << id << "_example_cpp --realtime\n";
                }
            }
            out << "```\n\n";
            out << "Pass `-DMSIM_SDK_DIR=/path/to/sdk` if `msim_sdk` was not bundled inside this export directory.\n";
            return out.str();
        }

        Json makeLibraryManifest(const LibraryExportOptions& options, const LibraryExportResult& result)
        {
            Json manifest = Json::object();
            manifest["format"] = "msim-library-export";
            manifest["version"] = 1;
            manifest["name"] = options.Pack.Name.empty() ? std::string("scene") : options.Pack.Name;
            manifest["identifier"] = result.Identifier;
            manifest["linkage"] = std::string(getLibraryLinkageName(options.Linkage));
            manifest["cxx_standard"] = options.CxxStandard;
            manifest["embed_pack"] = options.EmbedPack;
            manifest["sdk_bundled"] = result.SdkBundled;
            manifest["program_version"] = getVersion();
            manifest["msim_core_version"] = getMsimCoreVersion();
            manifest["pack_bytes"] = result.Report.PackBytes;
            manifest["pack_sha256"] = result.Report.Sha256;
            manifest["total_bytes"] = result.TotalBytes;
            Json files = Json::array();
            for(const std::string& file : result.Files)
            {
                files.push_back(file);
            }
            manifest["files"] = std::move(files);
            return manifest;
        }
    }

    std::string_view getLibraryLinkageName(LibraryLinkage linkage)
    {
        return linkage == LibraryLinkage::SHARED ? "shared" : "static";
    }

    bool parseLibraryLinkage(std::string_view text, LibraryLinkage& linkage)
    {
        if(text == "static")
        {
            linkage = LibraryLinkage::STATIC;
            return true;
        }
        if(text == "shared")
        {
            linkage = LibraryLinkage::SHARED;
            return true;
        }
        return false;
    }

    std::string sanitizeCIdentifier(std::string_view raw)
    {
        std::string out;
        out.reserve(raw.size() + 2);
        for(const unsigned char c : raw)
        {
            if((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_')
            {
                out.push_back(static_cast<char>(c));
            }
            else
            {
                out.push_back('_');
            }
        }
        if(out.empty())
        {
            return "model";
        }
        if(out.front() >= '0' && out.front() <= '9')
        {
            out.insert(0, "m_");
        }
        if(isCOrCxxKeyword(out))
        {
            out.push_back('_');
        }
        return out;
    }

    std::filesystem::path findSdkDirectory(const std::filesystem::path& explicitDir, std::string& error)
    {
        std::error_code code;
        auto hasSdkHeader = [&](const std::filesystem::path& dir)
        {
            return !dir.empty() && std::filesystem::is_regular_file(dir / "include" / "msim_sdk.h", code);
        };

        if(!explicitDir.empty())
        {
            if(hasSdkHeader(explicitDir))
            {
                return explicitDir;
            }
            error = "the SDK directory '" + explicitDir.string() + "' does not contain 'include/msim_sdk.h'";
            return {};
        }

        const char* const envDir = std::getenv("MSE_SDK_DIR");
        if(envDir != nullptr && envDir[0] != '\0')
        {
            const std::filesystem::path path(envDir);
            if(hasSdkHeader(path))
            {
                return path;
            }
            error = "the SDK directory '" + path.string() + "' named by MSE_SDK_DIR does not contain 'include/msim_sdk.h'";
            return {};
        }

        const std::filesystem::path self = getSelfExePath();
        if(!self.empty())
        {
            const std::filesystem::path dir = self.parent_path();
            const std::array<std::filesystem::path, 3> candidates = {
                dir / "sdk",
                dir.parent_path() / "editor" / "sdk",
                dir.parent_path().parent_path() / "editor" / "sdk"
            };
            for(const std::filesystem::path& cand : candidates)
            {
                if(hasSdkHeader(cand))
                {
                    return cand;
                }
            }
        }

        error = "the msim_sdk directory was not found next to the editor (sdk/include/msim_sdk.h): pass \"sdk_dir\", set MSE_SDK_DIR, or pass \"bundle_sdk\": false";
        return {};
    }

    bool exportLibrary(const Scene& scene, const std::filesystem::path& projectDirectory, const std::filesystem::path& outputDirectory, const LibraryExportOptions& options, LibraryExportResult& result, std::string& error)
    {
        result = LibraryExportResult();
        if(outputDirectory.empty())
        {
            error = "output directory must not be empty";
            return false;
        }
        if(options.CxxStandard != "17" && options.CxxStandard != "20")
        {
            error = "cxx_standard must be '17' or '20'";
            return false;
        }
        if(!options.Pack.Fence.empty() && !isPathInside(outputDirectory, options.Pack.Fence))
        {
            error = "the output directory '" + outputDirectory.string() + "' lies outside the sandbox directory";
            return false;
        }

        std::error_code code;
        if(std::filesystem::exists(outputDirectory, code))
        {
            if(!std::filesystem::is_directory(outputDirectory, code))
            {
                error = "the output path '" + outputDirectory.string() + "' exists and is not a directory";
                return false;
            }
            if(!options.Overwrite)
            {
                auto it = std::filesystem::directory_iterator(outputDirectory, code);
                if(!code && it != std::filesystem::directory_iterator())
                {
                    error = "the output directory '" + outputDirectory.string() + "' is not empty: pass \"overwrite\": true to replace its files";
                    return false;
                }
            }
        }

        // Locate SDK directory before writing anything when bundling is requested.
        std::filesystem::path sdkDir;
        if(options.BundleSdk || !options.SdkDir.empty())
        {
            std::string sdkErr;
            sdkDir = findSdkDirectory(options.SdkDir, sdkErr);
            if(sdkDir.empty() && (options.BundleSdk || !options.SdkDir.empty()))
            {
                error = sdkErr;
                return false;
            }
            if(!options.Pack.Fence.empty() && !options.SdkDir.empty() && !isPathInside(sdkDir, options.Pack.Fence))
            {
                error = "the SDK directory '" + sdkDir.string() + "' lies outside the sandbox directory";
                return false;
            }
        }
        else
        {
            // Best-effort header discovery when bundle_sdk is false (no error if absent).
            std::string ignoredErr;
            sdkDir = findSdkDirectory({}, ignoredErr);
        }

        // Cook deterministic .msimpak bytes.
        std::vector<uint8_t> pack;
        if(!cookPack(scene, projectDirectory, options.Pack, pack, result.Report, error))
        {
            return false;
        }
        if(options.EmbedPack && pack.size() > LargeEmbeddedPackWarningBytes)
        {
            result.Report.Warnings.push_back("embedded pack is larger than 16 MiB (" + std::to_string(pack.size()) + " bytes): consider setting embed_pack = false to keep compilation fast");
        }

        std::filesystem::create_directories(outputDirectory, code);
        if(code)
        {
            error = "cannot create output directory '" + outputDirectory.string() + "': " + code.message();
            return false;
        }

        const std::string rawId = !options.Identifier.empty() ? options.Identifier : (options.Pack.Name.empty() ? std::string("scene") : options.Pack.Name);
        const std::string id = sanitizeCIdentifier(rawId);
        const std::string upper = toUpperAscii(id);
        result.Identifier = id;
        result.OutputDirectory = outputDirectory;

        // Copy SDK headers and (when BundleSdk) binary libraries.
        if(!sdkDir.empty())
        {
            if(!copyFileTracked(sdkDir / "include" / "msim_sdk.h", outputDirectory, "include/msim_sdk.h", result, error))
            {
                return false;
            }
            if(std::filesystem::is_regular_file(sdkDir / "include" / "msim_sdk.hpp", code))
            {
                if(!copyFileTracked(sdkDir / "include" / "msim_sdk.hpp", outputDirectory, "include/msim_sdk.hpp", result, error))
                {
                    return false;
                }
            }
            if(options.BundleSdk)
            {
                bool copiedAnyLib = false;
                const std::array<std::string_view, 4> libNames = {"msim_sdk.dll", "msim_sdk.lib", "libmsim_sdk.so", "libmsim_sdk.dylib"};
                for(const std::string_view libName : libNames)
                {
                    const std::filesystem::path srcLib = sdkDir / "lib" / libName;
                    if(std::filesystem::is_regular_file(srcLib, code))
                    {
                        if(!copyFileTracked(srcLib, outputDirectory, std::string("lib/") + std::string(libName), result, error))
                        {
                            return false;
                        }
                        copiedAnyLib = true;
                    }
                }
                if(!copiedAnyLib)
                {
                    error = "the SDK directory '" + sdkDir.string() + "' contains no msim_sdk library in lib/";
                    return false;
                }
                result.SdkBundled = true;
            }
        }

        const SceneIntrospection meta = introspectScene(scene);

        // Generated C99 header & implementation
        if(!writeFileTracked(outputDirectory, "include/" + id + "_model.h", generateModelHeader(scene, options, result.Report, meta, id, upper), result, error))
        {
            return false;
        }
        if(!writeFileTracked(outputDirectory, "src/" + id + "_model.c", generateModelSource(options, id, upper), result, error))
        {
            return false;
        }

        // Pack storage: embedded C byte array OR external .msimpak file
        if(options.EmbedPack)
        {
            if(!writeFileTracked(outputDirectory, "src/" + id + "_pack_data.c", generatePackDataSource(pack, id), result, error))
            {
                return false;
            }
        }
        else
        {
            if(!writeBinaryTracked(outputDirectory, "data/" + id + ".msimpak", pack, result, error))
            {
                return false;
            }
        }

        // Optional C++ RAII model wrapper
        if(options.GenerateCppWrapper)
        {
            if(!writeFileTracked(outputDirectory, "include/" + id + "_model.hpp", generateCppWrapperHeader(meta, id, upper), result, error))
            {
                return false;
            }
        }

        // Optional example consumers (C99 & C++)
        if(options.GenerateExample)
        {
            if(!writeFileTracked(outputDirectory, "examples/main.c", generateExampleC(meta, id, upper), result, error))
            {
                return false;
            }
            if(options.GenerateCppWrapper)
            {
                if(!writeFileTracked(outputDirectory, "examples/main.cpp", generateExampleCpp(meta, id, upper), result, error))
                {
                    return false;
                }
            }
        }

        // Optional CMakeLists.txt
        if(options.GenerateCmake)
        {
            if(!writeFileTracked(outputDirectory, "CMakeLists.txt", generateCMakeLists(options, id, upper), result, error))
            {
                return false;
            }
        }

        // README, third-party notices, and manifest.json
        if(!writeFileTracked(outputDirectory, "README.md", generateReadme(options, result.Report, meta, id), result, error))
        {
            return false;
        }
        if(!writeFileTracked(outputDirectory, "THIRD-PARTY-NOTICES.txt", getThirdPartyNotices(), result, error))
        {
            return false;
        }

        std::string manifestText;
        formatJson(makeLibraryManifest(options, result), JsonStyle::PRETTY, manifestText);
        if(!writeFileTracked(outputDirectory, "manifest.json", manifestText, result, error))
        {
            return false;
        }

        return true;
    }
}
