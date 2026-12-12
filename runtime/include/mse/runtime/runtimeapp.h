#pragma once

#include <cstdint>
#include <filesystem>
#include <string>
#include <string_view>
#include <vector>

#include "mse/core/events.h"
#include "mse/core/pack.h"
#include "mse/render/mechanismoverlay.h"
#include "mse/render/renderquality.h"
#include "mse/render/orbitcamera.h"

// msim-runtime: the program that plays an exported scene. docs/pack-format.md states where it looks for its pack
// and what its exit statuses mean.
namespace mse::runtime
{
    // Exit statuses of msim-runtime (docs/pack-format.md).
    inline constexpr int32_t ExitOk = 0;
    // The run failed (the model could not be simulated, a script error), a frame failed, an output file could not
    // be written, or validation reported a message.
    inline constexpr int32_t ExitRunFailed = 1;
    inline constexpr int32_t ExitUsage = 2;
    // No scene: the program carries no pack and none was given or found; or the file given does not exist.
    inline constexpr int32_t ExitNoPack = 3;
    inline constexpr int32_t ExitTruncated = 4;
    inline constexpr int32_t ExitCorrupt = 5;
    inline constexpr int32_t ExitVersion = 6;
    inline constexpr int32_t ExitNotAPack = 7;
    inline constexpr int32_t ExitLimit = 8;
    inline constexpr int32_t ExitIo = 9;

    // The exit status of a pack that was refused; ExitOk for NONE.
    int32_t getPackExitStatus(PackError error);

    // Bounds of the file of injected input (--inject).
    inline constexpr uint64_t MaxInjectBytes = 1024ull * 1024;
    inline constexpr uint32_t MaxInjectLines = 100000;
    // Most frames of a run with --frames: at 60 frames per second more than a day.
    inline constexpr uint32_t MaxFrames = 10000000;
    // Longest wall-clock time of --verify in seconds unless --verify-seconds says otherwise (at most
    // MaxVerifySeconds, a week); a run that has not ended by then is reported as not finished (status 1).
    inline constexpr double VerifyMaxSeconds = 3600.0;
    inline constexpr double MaxVerifySeconds = 604800.0;

    struct RuntimeOptions
    {
        // The pack file: --pack FILE or the first argument. Empty: the program's own pack, or the one beside it.
        std::string Pack;
        // --headless: no window; needs --frames (or one of --verify, --info, --licenses).
        bool Headless = false;
        // --frames N: exit after N frames. 0: until the window is closed.
        uint32_t Frames = 0;
        // --screenshot FILE: the last frame as a PNG file. Needs --frames.
        std::string Screenshot;
        // --verify: run the scene to its end without a graphics device and print what identifies the results.
        bool Verify = false;
        // --save-results FILE: with --verify, write the recording as a results file (.msimres).
        std::string SaveResults;
        // --verify-seconds S: with --verify, the longest the run may take (wall clock).
        double VerifySeconds = VerifyMaxSeconds;
        // --width, --height: the window or the offscreen frame; 0: the pack's.
        uint32_t Width = 0;
        uint32_t Height = 0;
        // --hud / --no-hud: the status window at start; neither: as the pack says.
        bool Hud = false;
        bool NoHud = false;
        // --window / --no-window: force windowed 3D visualization or headless real-time console runner (default: the pack's visualization setting).
        bool Window = false;
        bool NoWindow = false;
        // --controls / --no-controls: show or hide the interactive playback controls bar (default: the pack's controls setting).
        bool Controls = false;
        bool NoControls = false;
        // --loop / --no-loop: automatically restart at end_time (default: the pack's loop setting; always false under --verify).
        bool Loop = false;
        bool NoLoop = false;
        // --infinite / --no-infinite: run continuously past end_time (default: the pack's infinite setting; always false under --verify).
        bool Infinite = false;
        bool NoInfinite = false;
        // --record / --no-record: record frames and contact events (default: the pack's record setting; always true under --verify).
        bool Record = false;
        bool NoRecord = false;
        // --fullscreen / --no-vsync: borderless fullscreen and vertical sync override.
        bool Fullscreen = false;
        bool NoVsync = false;
        // --paused: the run starts paused.
        bool Paused = false;
        // --speed X: the real-time factor at start (default: the pack's speed).
        bool HasSpeed = false;
        double Speed = 1.0;
        // --steps N (headless): take N steps before the first frame; the run is paused after them.
        uint32_t Steps = 0;
        // --camera yaw,pitch,distance,tx,ty,tz[,fov][,orthographic|perspective]: the free camera with these
        // numbers (the editor's view.get: yaw, pitch, distance, target, field_of_view, projection). Without the
        // last word the view is a perspective one.
        bool HasCamera = false;
        OrbitCamera Camera;
        // --mechanism auto|off|shapes|wires|both ("on" is wires): how the mechanism is drawn at start, whatever the
        // pack says.
        bool HasMechanism = false;
        MechanismMode Mechanism = MechanismMode::AUTO;
        // --quality low|medium|high|ultra: the graphics quality, whatever the pack says.
        bool HasQuality = false;
        QualityPreset Quality = QualityPreset::HIGH;
        // --inject FILE (headless): input events by frame.
        std::string Inject;
        // --info: print the pack's description and entries, check every checksum.
        bool Info = false;
        bool Licenses = false;
        bool ShowVersion = false;
        bool ShowHelp = false;
        // --validation: ask for Vulkan validation; a message makes the status 1.
        bool Validation = false;
        // --stats FILE (headless): timings as JSON.
        std::string Stats;
        // --allow-external-outputs / --no-external-outputs: override whether external signal output blocks write outside the pack (always false under --verify).
        bool AllowExternalOutputs = false;
        bool NoExternalOutputs = false;
    };

    // Reads the command line (without the program name). False with `message` (one line) if it is wrong. With
    // ShowHelp set, `message` is the help text.
    bool parseRuntimeOptions(const std::vector<std::string>& arguments, RuntimeOptions& options, std::string& message);

    // "msim-runtime <version> (msim-core v<version>)"
    std::string getVersionLine();

    // Where the pack of an exported program lies in its file.
    struct PackLocation
    {
        bool Found = false;
        uint64_t Offset = 0;
        uint64_t Size = 0;
    };

    // Looks for the pack a program file carries (step 1 of the search, docs/pack-format.md):
    //   NONE with location.Found: the file ends with a trailer, and the pack lies where the location says;
    //   NONE without: a plain program (or no ELF file at all): no pack;
    //   TRUNCATED: no trailer, but the file is longer than the program its ELF headers describe - what was
    //   appended lost its end; CORRUPT: a damaged trailer; IO: the file cannot be read.
    // `error` is one line that names the file, for everything but NONE.
    PackError findOwnPack(const std::filesystem::path& program, PackLocation& location, std::string& error);

    // An event of the injected input: posted before the frame `Frame` (0 is the first) is drawn.
    struct InjectedEvent
    {
        uint32_t Frame = 0;
        Event What;
    };

    // The events of an --inject file, in the order of their frames (those of one frame in the order of the
    // file). A line is "<frame> key_down <key>", "<frame> key_up <key>" (key names: findKeyCode; upper case is
    // accepted), "<frame> mouse_move <x> <y>" (framebuffer pixels), "<frame> mouse_down <button>", "<frame>
    // mouse_up <button>" (left, right, middle), "<frame> scroll <dy>"; empty lines and lines that start with '#'
    // are skipped. False with `error` ("line N: ...") for a line that is none of these, a frame at or beyond
    // `frames`, or more than MaxInjectLines lines.
    bool parseInjectedEvents(std::string_view text, uint32_t frames, std::vector<InjectedEvent>& events, std::string& error);

    // The program: reads the command line, finds the pack and runs the mode asked for. `program` is the program's
    // own file (main gives "/proc/self/exe"). Returns the exit status.
    int32_t runtimeMain(const std::vector<std::string>& arguments, const std::filesystem::path& program);
}
