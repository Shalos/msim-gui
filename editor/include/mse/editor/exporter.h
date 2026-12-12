#pragma once

#include <cstdint>
#include <filesystem>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "mse/core/json.h"
#include "mse/core/pack.h"
#include "mse/render/mechanismoverlay.h"
#include "mse/render/renderquality.h"
#include "mse/scene/scene.h"

// The export: what goes into the pack of a scene (docs/pack-format.md), the exported program (the runtime program
// with the pack and its trailer appended), the manifest written beside it, and the check of an exported file.
// Nothing here needs a session or the command registry; export.pack, export.runtime and export.inspect
// (exportcommands.cpp) are these functions behind commands.
namespace mse::editor
{
    // Most files a pack is made of (the bound of a pack's index).
    inline constexpr uint32_t MaxExportEntries = MaxPackEntries;
    // The size of a pack unless the export is told otherwise: 4 GiB, far above a scene with its textures and
    // panoramas. The files are held in memory while the pack is built.
    inline constexpr uint64_t DefaultMaxExportBytes = 4ull * 1024 * 1024 * 1024;
    // Most script files the require graph of a scene is followed through, and most files a directory of the
    // include list adds.
    inline constexpr uint32_t MaxExportScriptFiles = 4096;
    inline constexpr uint32_t MaxExportIncludedFiles = 4096;
    // Most entries of each list of a report (left out, dynamic requires); a warning says how many there were in
    // all when there were more.
    inline constexpr uint32_t MaxExportReportLines = 1000;
    // Largest runtime program the export reads: 1 GiB (the program is some tens of megabytes).
    inline constexpr uint64_t MaxRuntimeProgramBytes = 1ull * 1024 * 1024 * 1024;
    // Longest name and window title of an exported scene (bytes), and the window sizes a program can be given.
    inline constexpr uint32_t MaxExportNameBytes = 256;
    inline constexpr uint32_t MinExportWindowSize = 16;
    inline constexpr uint32_t MaxExportWindowSize = 16384;

    struct ExportOptions
    {
        // The scene's name (the manifest, the program's window unless Title is given). Empty: "scene".
        std::string Name;
        // The window's title. Empty: the name.
        std::string Title;
        // The window's size at start.
        uint32_t Width = 1280;
        uint32_t Height = 720;
        // Whether the program shows its small status window at start.
        bool Hud = true;
        // Whether the exported program opens a 3D visualization window (false: headless real-time console/daemon runner).
        bool Visualization = true;
        // Whether the windowed runtime shows the interactive bottom playback controls bar.
        bool Controls = false;
        // Whether the simulation automatically restarts when it reaches end_time.
        bool Loop = false;
        // Whether the windowed runtime starts paused (ignored in non-interactive headless real-time mode).
        bool StartPaused = false;
        // Real-time playback speed multiplier at start (0.01 to 100.0).
        double Speed = 1.0;
        // Whether external signal output blocks (file/socket/MQTT/ROS 2) are enabled by default in the exported program.
        bool AllowExternalOutputs = false;
        // Whether interactive 3D camera orbit/pan/zoom/frame is enabled in the windowed runtime.
        bool AllowCameraControl = true;
        // Whether the windowed runtime starts borderless fullscreen on the primary monitor.
        bool Fullscreen = false;
        // Whether vertical sync is enabled in the windowed runtime (composed with quality preset and --no-vsync).
        bool VSync = true;
        // True: simulation runs continuously past end_time (infinite play; omitted from info.json when false).
        bool Infinite = false;
        // False: skip SimRecording frame & contact log appends for O(1) memory (omitted from info.json when true).
        bool Record = true;
        // How the program draws the model's mechanism, as the editor's viewport draws it in the same mode: SHAPES
        // (lit shapes of bodies without a mesh, joints, spring-dampers, points of interest), WIRES (the links of
        // bodies without a mesh and the glyphs), BOTH, OFF (the key M steps through them). AUTO: SHAPES if the scene
        // has a body that is not the ground and shows no mesh, else OFF.
        MechanismMode Mechanism = MechanismMode::AUTO;
        // The graphics quality the program draws with (a preset; mse/render/renderquality.h); its --quality
        // overrides it.
        QualityPreset Quality = QualityPreset::HIGH;
        // Files or directories, relative to the project directory and inside it, that are packed although nothing
        // names them: what a script requires under a computed name. A directory adds every regular file below it.
        std::vector<std::string> Include;
        // A reference that does not load is listed in the report (LeftOut) instead of failing the export.
        bool AllowMissing = false;
        // A directory (links resolved) outside which no file is read for the pack, whatever a field, a require or
        // the include list names (the editor's --sandbox-dir); empty: none.
        std::filesystem::path Fence;
        // Largest pack, in bytes.
        uint64_t MaxPackBytes = DefaultMaxExportBytes;
        // The seed of the scripts' random numbers and the bounds of the script state in the exported program: the
        // values of a run in the editor (ScriptRunOptions, ScriptLimits) unless changed.
        uint64_t Seed = 1;
        uint64_t ScriptInstructions = 10000000;
        double ScriptMemoryMb = 64.0;
    };

    struct ExportEntry
    {
        std::string Name;
        PackEntryKind Kind = PackEntryKind::FILE;
        uint64_t Bytes = 0;
        uint32_t Crc = 0;
    };

    // A reference that was not packed (ExportOptions::AllowMissing).
    struct ExportLeftOut
    {
        // The reference as the component holds it, or the module name of a require.
        std::string Reference;
        // The entity's name and "<Component>.<field>"; both empty for a module a script file requires.
        std::string Entity;
        std::string Field;
        std::string Reason;
    };

    // A require whose module name is not one literal: it cannot be followed when the pack is made.
    struct ExportDynamicRequire
    {
        std::string File;
        uint32_t Line = 0;
        // The source line, without the white space around it (at most 200 bytes).
        std::string Text;
    };

    struct ExportReport
    {
        // The pack's entries in the order of the pack (by name).
        std::vector<ExportEntry> Entries;
        // At most MaxExportReportLines each; the counts are of all of them (a warning says when they differ).
        std::vector<ExportLeftOut> LeftOut;
        std::vector<ExportDynamicRequire> DynamicRequires;
        uint64_t LeftOutCount = 0;
        uint64_t DynamicRequireCount = 0;
        // What the cooked scene leaves out of the document: "editor data: plots, spectrum", "NodeLayout
        // components: 3".
        std::vector<std::string> Dropped;
        std::vector<std::string> Warnings;
        uint64_t PackBytes = 0;
        // SHA-256 of the pack's bytes, 64 hexadecimal digits.
        std::string Sha256;

        // {"bytes", "sha256", "entries": [{name, kind, bytes, crc32}], "left_out": [{reference, entity, field,
        // reason}], "dynamic_requires": [{file, line, text}], "dropped": [...], "warnings": [...]}
        Json ToJson() const;
    };

    // The warning of a report for a scene of which the exported program draws nothing: no entity has a Mesh with
    // an asset, and the mechanism is not drawn either - the options say OFF, or another mode and the scene has no
    // body that the mechanism would show (isExportDrawn).
    inline constexpr std::string_view NoMeshWarning = "the scene has no Mesh: the exported program simulates it but draws nothing except its status window (msim-runtime --verify checks the run)";

    // Makes the pack of a document (docs/pack-format.md, "What a pack of a scene holds"):
    //   - the scene as a compiled model, without its editor data and its NodeLayout components - nothing else is
    //     changed, so the model built from it is the document's;
    //   - every file the scene's asset fields lead to, found by loading each reference through an asset registry
    //     of its own on `projectDirectory` and keeping what was read (a glTF file brings its buffers and images);
    //   - the script files of the Script components (enabled or not), and the modules they require with a literal
    //     name, followed through the modules; nothing outside the project directory;
    //   - what the include list names; the pack's description; the third-party notices.
    // The same document with the same files gives the same bytes, wherever the project directory lies.
    // Returns false with `error` (one line) for: a reference that is an absolute path, a reference or a required
    // module that does not load (unless AllowMissing), a script file outside the project directory, an included
    // name that does not exist or leads outside, a project file whose name starts with ".msimpak/", options out of
    // range, more files or bytes than the bounds. `report` is filled as far as the export came. Its warnings: one
    // for requires that cannot be followed, and NoMeshWarning.
    bool cookPack(const Scene& document, const std::filesystem::path& projectDirectory, const ExportOptions& options, std::vector<uint8_t>& pack, ExportReport& report, std::string& error);

    // Whether the exported program draws anything of the scene with these options: an entity has a Mesh with an
    // asset, or the mechanism is drawn and has something to show - with AUTO a body that is not the ground and
    // shows no mesh, with SHAPES, WIRES or BOTH any body. False is what NoMeshWarning says.
    bool isExportDrawn(const Scene& scene, MechanismMode mechanism);

    // The scene as cookPack packs it: a copy of the document without editor data and NodeLayout components, with
    // the same entities, identifiers and order. `dropped` gets a line for each kind of thing that was left out.
    std::unique_ptr<Scene> cookScene(const Scene& document, std::vector<std::string>& dropped);

    // A use of require in a script's text.
    struct RequireUse
    {
        uint32_t Line = 0;
        // True: the argument is one string literal, and Module is its content. False: anything else (a variable,
        // a concatenation, require used as a value), and Module is empty.
        bool Literal = false;
        std::string Module;
        // The source line without the white space around it (at most 200 bytes).
        std::string Text;
    };

    // Most uses of require that are reported for one file.
    inline constexpr uint32_t MaxRequireUses = 4096;

    // The uses of the global function require in Lua source: `require("a.b")`, `require 'a.b'`, `require [[a.b]]`
    // and every other form the call can take, also through `_G.require` and `_ENV.require`. Comments and the contents
    // of strings are skipped; a name that only ends in "require" is no use. A field of that name of another table
    // (`x.require`, `x:require`) and an index by the string (`t["require"]`) may be the function under another name:
    // each is a use that is not Literal, which the export lists as one it cannot follow.
    std::vector<RequireUse> scanRequires(std::string_view text);

    // The file a module name stands for, as the script host resolves it ("a.b" -> "a/b.lua"); false if the name is
    // not one the host accepts.
    bool getModuleFile(std::string_view module, std::string& file);

    // Writes the exported program: the bytes of the runtime program, the pack, and the trailer that says where the
    // pack lies (mse/core/pack.h) - to a temporary file beside `output`, which then takes its place with mode 0755.
    // The runtime program is not executed and not changed: any ELF program file is taken. Returns false with
    // `error` if the runtime cannot be read or is larger than MaxRuntimeProgramBytes, is no ELF program file,
    // carries a pack already or has other bytes after its end, or if the output cannot be written.
    bool writeExportedProgram(const std::filesystem::path& runtime, std::span<const uint8_t> pack, const std::filesystem::path& output, uint64_t& runtimeBytes, std::string& error);

    // The runtime program an export uses when none is named: the file the environment variable MSE_RUNTIME_PATH
    // names, else "msim-runtime" in the directory of this program's own file. An empty path with `error` if there
    // is none.
    std::filesystem::path findRuntimeProgram(std::string& error);

    // The manifest written beside an exported program (docs/pack-format.md): "format" ("msim-export-manifest"),
    // "version", "name", "mechanism" (the option: "auto", "off", "shapes", "wires" or "both"), "quality" (the preset),
    // "program_version", "msim_core_version",
    // "runtime_bytes", "pack_offset", "pack_bytes", "pack_sha256", "total_bytes", "entries", "left_out", "notices"
    // (the name of the notices file, or null).
    Json makeManifest(const ExportOptions& options, const ExportReport& report, uint64_t runtimeBytes, std::string_view noticesFile);

    // Checks a pack file or an exported program: the trailer if there is one, the pack's header and index, every
    // entry's checksum, the pack's description. `result`: "kind" ("pack" or "executable"), "pack_offset",
    // "pack_bytes", "sha256", "info" (the description as it is in the pack), "entries" (name, kind, bytes, crc32),
    // "verified" (true). Returns false with `error` - the reader's line, which names the file and what is wrong.
    bool inspectExport(const std::filesystem::path& path, Json& result, std::string& error);

    // The notices of the third-party code in the exported program: the text of .msimpak/notices.txt and of the
    // file written beside an exported program. Generated at build time from docs/third-party.md.
    std::string_view getThirdPartyNotices();

    // The name an export gives a scene: the options' name, else the stem of the document's file, else "scene".
    std::string getExportName(const ExportOptions& options, const std::filesystem::path& documentPath);

    // Linkage of a generated C/C++ model library wrapper (exportLibrary / export.library).
    enum class LibraryLinkage : uint8_t
    {
        STATIC = 0,
        SHARED
    };

    std::string_view getLibraryLinkageName(LibraryLinkage linkage);
    bool parseLibraryLinkage(std::string_view text, LibraryLinkage& linkage);

    // Options for exporting a scene as a standalone C/C++ library + headers + CMake project wrapping msim_sdk.
    struct LibraryExportOptions
    {
        ExportOptions Pack;
        // Sanitized C identifier / namespace stem; empty derives from Pack.Name.
        std::string Identifier;
        LibraryLinkage Linkage = LibraryLinkage::STATIC;
        // C++ standard for generated CMakeLists.txt ("17" or "20").
        std::string CxxStandard = "20";
        // True: embed the cooked .msimpak byte array inside src/<id>_pack_data.c. False: write data/<id>.msimpak.
        bool EmbedPack = true;
        bool GenerateCmake = true;
        bool GenerateCppWrapper = true;
        bool GenerateExample = true;
        // True: copy msim_sdk headers and shared/import libraries from the discovered SDK directory into the output.
        bool BundleSdk = true;
        // True: allow writing into a non-empty existing output directory.
        bool Overwrite = false;
        // Optional explicit SDK directory (containing include/msim_sdk.h and lib/). Empty: auto-discover.
        std::filesystem::path SdkDir;
    };

    struct LibraryExportResult
    {
        ExportReport Report;
        std::string Identifier;
        std::filesystem::path OutputDirectory;
        // Relative forward-slash paths of every file written into OutputDirectory.
        std::vector<std::string> Files;
        bool SdkBundled = false;
        uint64_t TotalBytes = 0;
    };

    // Locates the msim_sdk staging directory (containing include/msim_sdk.h): checks explicitDir, MSE_SDK_DIR,
    // <self>/sdk, <self>/../editor/sdk, and <self>/../../editor/sdk. Returns empty path with error on failure.
    std::filesystem::path findSdkDirectory(const std::filesystem::path& explicitDir, std::string& error);

    // Converts an arbitrary string into a valid, non-keyword C/C++ identifier (fallback "model").
    std::string sanitizeCIdentifier(std::string_view raw);

    // Exports a scene into outputDirectory as a portable C99/C++ library + CMake project using msim_sdk.
    bool exportLibrary(const Scene& scene, const std::filesystem::path& projectDirectory, const std::filesystem::path& outputDirectory, const LibraryExportOptions& options, LibraryExportResult& result, std::string& error);
}
