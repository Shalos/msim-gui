#include "runtimeapp.h"

#include <algorithm>
#include <atomic>
#include <charconv>
#include <chrono>
#include <cmath>
#include <csignal>
#include <format>
#include <iostream>
#include <memory>
#include <optional>
#include <span>
#include <thread>
#include <vector>

#include "mse/app/application.h"
#include "mse/scene/blockrules.h"
#include "mse/core/args.h"
#include "mse/core/fileio.h"
#include "mse/core/json.h"
#include "mse/core/keycodes.h"
#include "mse/core/log.h"
#include "mse/core/version.h"
#include "mse/render/image.h"
#include "mse/runtime/player.h"
#include "mse/runtime/playerlayer.h"
#include "mse/sim/resultsfile.h"
#include "runtimenotices.h"

namespace mse::runtime
{
    namespace
    {
        // Limits of --width and --height: what a pack may ask for.
        constexpr uint32_t MinSize = MinPackWindowSize;
        constexpr uint32_t MaxSize = MaxPackWindowSize;
        // Most frame times --stats keeps for the median (800 KB; --frames allows 10,000,000 frames).
        constexpr uint64_t MaxStatsFrames = 100000;

        std::atomic<bool> HeadlessStopRequested{false};

        void onHeadlessSignal(int)
        {
            HeadlessStopRequested.store(true);
        }

        constexpr std::string_view HelpTail = R"(
The scene is looked for in this order: the pack appended to this program's own file (an exported program);
the pack file given as PACK or with --pack; the file '<this program>.msimpak' beside the program.

Keys: Space play/pause, R restart, + and - double and halve the speed, H the status window, M the mechanism
(meshes, shapes, wires, both, off, as the editor's viewport draws them), C the scene's camera or the free camera, F frame
the scene, Esc quit. Mouse (free camera): left drag turns, right or middle drag moves, the wheel zooms. Scripts
see the same input.

Injected input (--inject FILE), one event per line, <frame> counted from 0:
  <frame> key_down <key>      <frame> key_up <key>       (a ... z, 0 ... 9, space, enter, left, f1, ...)
  <frame> mouse_move <x> <y>  <frame> mouse_down <button>  <frame> mouse_up <button>  (left, right, middle)
  <frame> scroll <dy>

Exit status: 0 ok; 1 the run failed (the model, a script) or a frame failed; 2 wrong arguments; 3 no scene
(no pack found, or the file given does not exist); 4 the pack or the exported file is truncated; 5 the pack is
damaged; 6 the pack has a newer format version; 7 the file given is not a pack; 8 the pack exceeds a bound;
9 the file cannot be read.
)";

        // A finite number that is the whole text.
        bool parseNumber(std::string_view text, double& value)
        {
            const char* end = text.data() + text.size();
            const std::from_chars_result result = std::from_chars(text.data(), end, value);  // NOLINT(bugprone-suspicious-stringview-data-usage): bounded by end
            return !text.empty() && result.ec == std::errc() && result.ptr == end && std::isfinite(value);
        }

        bool parseCamera(const std::string& text, OrbitCamera& camera, std::string& message)
        {
            // The parts between the commas; at most nine are looked at: one more than the longest form has.
            std::vector<std::string_view> parts;
            uint64_t start = 0;
            while(parts.size() < 9)
            {
                const uint64_t comma = text.find(',', start);
                parts.push_back(std::string_view(text).substr(start, comma == std::string::npos ? std::string::npos : comma - start));
                if(comma == std::string::npos)
                {
                    break;
                }
                start = comma + 1;
            }
            // the projection, as view.get names it, may follow the numbers
            bool orthographic = false;
            if(parts.back() == "orthographic" || parts.back() == "perspective")
            {
                orthographic = parts.back() == "orthographic";
                parts.pop_back();
            }
            std::vector<double> numbers;
            for(const std::string_view part : parts)
            {
                double number = 0.0;
                if(!parseNumber(part, number))
                {
                    message = "--camera takes yaw,pitch,distance,tx,ty,tz[,fov] as numbers, and then orthographic or perspective if the projection is given";
                    return false;
                }
                numbers.push_back(number);
            }
            if(numbers.size() != 6 && numbers.size() != 7)
            {
                message = "--camera takes yaw,pitch,distance,tx,ty,tz[,fov][,orthographic|perspective]: six or seven numbers";
                return false;
            }
            if(std::fabs(numbers[1]) > MaxCameraPitch)
            {
                message = "--camera: the pitch must be between -" + formatDouble(MaxCameraPitch) + " and " + formatDouble(MaxCameraPitch);
                return false;
            }
            if(numbers[2] < MinCameraDistance || numbers[2] > MaxCameraDistance)
            {
                message = "--camera: the distance must be between " + formatDouble(MinCameraDistance) + " and " + formatDouble(MaxCameraDistance);
                return false;
            }
            if(numbers.size() == 7 && (numbers[6] < MinCameraFieldOfView || numbers[6] > MaxCameraFieldOfView))
            {
                message = "--camera: the field of view must be between " + formatDouble(MinCameraFieldOfView) + " and " + formatDouble(MaxCameraFieldOfView);
                return false;
            }
            camera = OrbitCamera();
            camera.Yaw = numbers[0];
            camera.Pitch = numbers[1];
            camera.Distance = numbers[2];
            camera.Target = Vec3(numbers[3], numbers[4], numbers[5]);
            if(numbers.size() == 7)
            {
                camera.FieldOfView = numbers[6];
            }
            camera.Orthographic = orthographic;
            return true;
        }

        // The words of a line, separated by spaces or tabs; at most `most`.
        std::vector<std::string_view> splitWords(std::string_view line, uint32_t most)
        {
            std::vector<std::string_view> words;
            uint64_t position = 0;
            while(position < line.size() && words.size() < most)
            {
                while(position < line.size() && (line[position] == ' ' || line[position] == '\t' || line[position] == '\r'))
                {
                    ++position;
                }
                uint64_t end = position;
                while(end < line.size() && line[end] != ' ' && line[end] != '\t' && line[end] != '\r')
                {
                    ++end;
                }
                if(end > position)
                {
                    words.push_back(line.substr(position, end - position));
                }
                position = end;
            }
            return words;
        }

        bool parseButton(std::string_view name, MouseButton& button)
        {
            if(name == "left")
            {
                button = MouseButton::LEFT;
            }
            else if(name == "right")
            {
                button = MouseButton::RIGHT;
            }
            else if(name == "middle")
            {
                button = MouseButton::MIDDLE;
            }
            else
            {
                return false;
            }
            return true;
        }

        // One line of injected input; false with `what` if it is none.
        bool parseInjectedLine(std::string_view line, uint32_t frames, InjectedEvent& event, std::string& what)
        {
            // one more word than the longest line has, so that a line with too many is seen
            const std::vector<std::string_view> words = splitWords(line, 5);
            if(words.size() < 2)
            {
                what = "expected '<frame> <event> ...'";
                return false;
            }
            uint32_t frame = 0;
            const std::from_chars_result number = std::from_chars(words[0].data(), words[0].data() + words[0].size(), frame);
            if(number.ec != std::errc() || number.ptr != words[0].data() + words[0].size())
            {
                what = "the frame '" + std::string(words[0].substr(0, 32)) + "' is not a whole number";
                return false;
            }
            if(frame >= frames)
            {
                what = "frame " + std::to_string(frame) + " is not drawn: the run has " + std::to_string(frames) + " frames (--frames)";
                return false;
            }
            event.Frame = frame;
            const std::string_view kind = words[1];
            if((kind == "key_down" || kind == "key_up") && words.size() == 3)
            {
                std::string name(words[2].substr(0, 32));
                for(char& c : name)
                {
                    c = c >= 'A' && c <= 'Z' ? static_cast<char>(c - 'A' + 'a') : c;
                }
                KeyCode key = KeyCode::UNKNOWN;
                if(!findKeyCode(name, key))
                {
                    what = "there is no key '" + name + "'";
                    return false;
                }
                event.What = Event::KeyChange(key, kind == "key_down");
                return true;
            }
            if(kind == "mouse_move" && words.size() == 4)
            {
                double x = 0.0;
                double y = 0.0;
                if(!parseNumber(words[2], x) || !parseNumber(words[3], y))
                {
                    what = "mouse_move takes two numbers";
                    return false;
                }
                event.What = Event::MouseMove(static_cast<float>(x), static_cast<float>(y));
                return true;
            }
            if((kind == "mouse_down" || kind == "mouse_up") && words.size() == 3)
            {
                MouseButton button = MouseButton::LEFT;
                if(!parseButton(words[2], button))
                {
                    what = "there is no mouse button '" + std::string(words[2].substr(0, 32)) + "' (left, right, middle)";
                    return false;
                }
                event.What = Event::MouseButtonChange(button, kind == "mouse_down");
                return true;
            }
            if(kind == "scroll" && words.size() == 3)
            {
                double dy = 0.0;
                if(!parseNumber(words[2], dy))
                {
                    what = "scroll takes a number";
                    return false;
                }
                event.What = Event::MouseScroll(0.0f, static_cast<float>(dy));
                return true;
            }
            what = "expected key_down <key>, key_up <key>, mouse_move <x> <y>, mouse_down <button>, mouse_up <button> or scroll <dy>";
            return false;
        }

        // The --inject file. False with `error` (one line that names the file).
        bool readInjectedEvents(const std::string& file, uint32_t frames, std::vector<InjectedEvent>& events, std::string& error)
        {
            std::error_code code;
            const uint64_t size = std::filesystem::file_size(file, code);
            if(code)
            {
                error = "--inject: '" + file + "' cannot be read";
                return false;
            }
            if(size > MaxInjectBytes)
            {
                error = "--inject: '" + file + "' is larger than " + std::to_string(MaxInjectBytes) + " bytes";
                return false;
            }
            const std::optional<std::string> text = readTextFile(file);
            if(!text.has_value())
            {
                error = "--inject: '" + file + "' cannot be read";
                return false;
            }
            std::string what;
            if(!parseInjectedEvents(*text, frames, events, what))
            {
                error = "--inject: '" + file + "': " + what;
                return false;
            }
            return true;
        }

        // The pack the program plays, or why there is none.
        struct FoundPack
        {
            std::shared_ptr<PackReader> Pack;
            int32_t Status = ExitOk;
            // One line for standard error when Pack is null.
            std::string Error;
        };

        // A pack file, or an exported program given as one: its appended pack. An exported program that lost the
        // end of its pack is truncated, as when it is run itself (findOwnPack).
        std::shared_ptr<PackReader> openPackFile(const std::filesystem::path& file, PackError& kind, std::string& error)
        {
            PackLocation location;
            const PackError status = findOwnPack(file, location, error);
            if(status == PackError::CORRUPT || status == PackError::TRUNCATED)
            {
                kind = status;
                return nullptr;
            }
            // without a trailer (or a file that cannot be read) the whole file is the pack: the reader says what
            // is wrong with it
            return PackReader::Open(file, location.Found ? location.Offset : 0, location.Found ? location.Size : 0, kind, error);
        }

        // The search of docs/pack-format.md: the program's own file, the file given, the file beside the program.
        FoundPack findPack(const RuntimeOptions& options, const std::filesystem::path& program)
        {
            FoundPack found;
            PackError kind = PackError::NONE;
            PackLocation own;
            const PackError ownStatus = findOwnPack(program, own, found.Error);
            if(ownStatus == PackError::IO)
            {
                logWarn("runtime", "this program cannot read its own file ({}): a pack appended to it is not looked for; give the scene as a pack file", found.Error);
                found.Error.clear();
            }
            else if(ownStatus != PackError::NONE)
            {
                found.Status = getPackExitStatus(ownStatus);
                return found;
            }
            else if(own.Found)
            {
                if(!options.Pack.empty())
                {
                    found.Status = ExitUsage;
                    found.Error = "this program carries its own scene and plays that: the pack '" + options.Pack + "' cannot be given to it";
                    return found;
                }
                found.Pack = PackReader::Open(program, own.Offset, own.Size, kind, found.Error);
                found.Status = getPackExitStatus(kind);
                return found;
            }
            if(!options.Pack.empty())
            {
                found.Pack = openPackFile(options.Pack, kind, found.Error);
                found.Status = getPackExitStatus(kind);
                return found;
            }
            // beside the program: the name the program's file has, links resolved
            std::error_code code;
            std::filesystem::path beside = std::filesystem::canonical(program, code);
            if(!code)
            {
                beside += ".msimpak";
                if(std::filesystem::exists(beside, code))
                {
                    found.Pack = openPackFile(beside, kind, found.Error);
                    found.Status = getPackExitStatus(kind);
                    return found;
                }
            }
            found.Status = ExitNoPack;
            found.Error = "no scene: this program carries no pack, none was given (PACK or --pack FILE)" + (code ? std::string() : " and there is no '" + beside.generic_string() + "'");
            return found;
        }

        // --info: the description, the entries, every checksum.
        int32_t printInfo(const PackReader& pack)
        {
            PackInfo info;
            PackError kind = PackError::NONE;
            std::string error;
            if(!readPackInfo(pack, info, kind, error))
            {
                std::cerr << "msim-runtime: " << error << std::endl;
                return getPackExitStatus(kind);
            }
            if(pack.Find(PackSceneName) == nullptr)
            {
                std::cerr << "msim-runtime: " << pack.GetName() << ": the pack has no entry '" << PackSceneName << "' (its scene)" << std::endl;
                return ExitCorrupt;
            }
            if(!pack.VerifyAll(error))
            {
                std::cerr << "msim-runtime: " << error << std::endl;
                return ExitCorrupt;
            }
            std::cout << "msim-runtime info: " << info.Name << "\n";
            std::cout << "pack: " << pack.GetPackSize() << " bytes, format version " << pack.GetFormatVersion() << ", " << pack.GetEntries().size() << " entries\n";
            std::cout << "description:\n"
                      << info.Text << (info.Text.ends_with('\n') ? "" : "\n");
            std::cout << "entries:\n";
            for(const PackEntry& entry : pack.GetEntries())
            {
                std::cout << std::format("  {:<8}{:>12}  {:08x}  {}\n", getPackEntryKindName(entry.Kind), entry.Size, entry.Crc, entry.Name);
            }
            std::cout << "verified: " << pack.GetEntries().size() << " entries" << std::endl;
            return ExitOk;
        }

        // --licenses: the notices of the pack that is played, else those compiled into the program.
        int32_t printLicenses(const PackReader* pack)
        {
            const PackEntry* entry = pack != nullptr ? pack->Find(PackNoticesName) : nullptr;
            std::vector<uint8_t> data;
            std::string error;
            // the notices are a few hundred kilobytes; 16 MiB bounds what is read
            if(entry != nullptr && pack->Read(*entry, 16ull * 1024 * 1024, data, error))
            {
                std::cout.write(reinterpret_cast<const char*>(data.data()), static_cast<std::streamsize>(data.size()));  // bytes as characters
            }
            else
            {
                const std::span<const uint8_t> notices = embedded::runtimeNotices();
                std::cout.write(reinterpret_cast<const char*>(notices.data()), static_cast<std::streamsize>(notices.size()));  // bytes as characters
            }
            std::cout.flush();
            return ExitOk;
        }

        // --verify: the run to its end, without a graphics device.
        int32_t verify(const RuntimeOptions& options, const std::shared_ptr<PackReader>& pack)
        {
            PackError kind = PackError::NONE;
            std::string error;
            PlayerOptions playerOptions;
            playerOptions.Paused = true;
            playerOptions.Loop = false;
            playerOptions.Infinite = false;
            playerOptions.Record = true;
            playerOptions.AllowExternalOutputs = false;
            const std::unique_ptr<RuntimePlayer> player = RuntimePlayer::Create(pack, playerOptions, kind, error);
            if(player == nullptr)
            {
                std::cerr << "msim-runtime: " << error << std::endl;
                return getPackExitStatus(kind);
            }
            std::string failure;
            if(player->Start(nullptr))
            {
                const SimStepOutcome outcome = player->RunToEnd(MaxRunSteps, options.VerifySeconds);
                if(outcome.BudgetReached)
                {
                    failure = "the run did not reach its end time within " + formatDouble(options.VerifySeconds) + " s (--verify-seconds gives it longer)";
                }
            }
            if(player->GetState() == SimState::FAILED)
            {
                failure = player->GetFailure();
            }
            const std::shared_ptr<SimRecording> recording = player->GetRecording();
            std::cout << "msim-runtime verify: " << player->GetInfo().Name << "\n";
            std::cout << "state: " << getSimStateName(player->GetState()) << "\n";
            std::cout << "steps: " << player->GetStepCount() << "\n";
            std::cout << "time: " << formatDouble(player->GetTime()) << "\n";
            std::cout << "samples: " << (recording != nullptr ? recording->GetSampleCount() : 0) << "\n";
            std::cout << "contact_events: " << (recording != nullptr ? recording->GetContactLog().GetEvents().size() : 0) << "\n";
            int32_t status = failure.empty() ? ExitOk : ExitRunFailed;
            if(recording != nullptr)
            {
                const std::string checksum = resultsChecksum(*recording, error);
                if(checksum.empty())
                {
                    failure = failure.empty() ? "the results cannot be written: " + error : failure;
                    status = ExitRunFailed;
                }
                else
                {
                    std::cout << "results_sha256: " << checksum << "\n";
                }
            }
            if(!failure.empty())
            {
                std::cout << "failure: " << failure << "\n";
            }
            std::cout.flush();
            if(!failure.empty())
            {
                std::cerr << "msim-runtime: " << failure << std::endl;
            }
            if(status == ExitOk && !options.SaveResults.empty() && !saveResults(*recording, options.SaveResults, error))
            {
                std::cerr << "msim-runtime: --save-results: " << error << std::endl;
                status = ExitRunFailed;
            }
            return status;
        }

        double millisecondsSince(std::chrono::steady_clock::time_point start)
        {
            return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
        }

        // Headless real-time console/daemon runner: zero Vulkan device and zero GLFW window.
        int32_t runHeadlessRealtime(const RuntimeOptions& options, const std::shared_ptr<PackReader>& pack, const PackInfo& info)
        {
            PackError kind = PackError::NONE;
            std::string error;
            PlayerOptions playerOptions;
            // Non-interactive headless runner always auto-runs.
            playerOptions.Paused = false;
            playerOptions.Speed = options.HasSpeed ? options.Speed : info.Speed;
            playerOptions.Loop = options.Loop || (!options.NoLoop && info.Loop);
            playerOptions.Infinite = options.Infinite || (!options.NoInfinite && info.Infinite);
            playerOptions.Record = options.Record || (!options.NoRecord && info.Record);
            playerOptions.AllowExternalOutputs = options.AllowExternalOutputs || (!options.NoExternalOutputs && info.AllowExternalOutputs);

            const std::unique_ptr<RuntimePlayer> player = RuntimePlayer::Create(pack, playerOptions, kind, error);
            if(player == nullptr)
            {
                std::cerr << "msim-runtime: " << error << std::endl;
                return getPackExitStatus(kind);
            }

            HeadlessStopRequested.store(false);
            const auto prevInt = std::signal(SIGINT, &onHeadlessSignal);
            const auto prevTerm = std::signal(SIGTERM, &onHeadlessSignal);

            std::cout << "msim-runtime headless: " << info.Name
                      << " (speed x" << formatDouble(playerOptions.Speed)
                      << ", loop=" << (playerOptions.Loop ? "on" : "off")
                      << ", infinite=" << (playerOptions.Infinite ? "on" : "off")
                      << ", record=" << (playerOptions.Record ? "on" : "off")
                      << ", external_outputs=" << (playerOptions.AllowExternalOutputs ? "on" : "off") << ")" << std::endl;

            if(!player->Start(nullptr))
            {
                std::signal(SIGINT, prevInt);
                std::signal(SIGTERM, prevTerm);
                std::cerr << "msim-runtime: " << player->GetFailure() << std::endl;
                return ExitRunFailed;
            }

            std::chrono::steady_clock::time_point last = std::chrono::steady_clock::now();
            while(!HeadlessStopRequested.load())
            {
                const SimState state = player->GetState();
                if(state == SimState::FAILED || (!playerOptions.Loop && state == SimState::FINISHED))
                {
                    break;
                }
                const std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now();
                const double dt = std::min(0.1, std::chrono::duration<double>(now - last).count());
                last = now;
                if(dt > 0.0)
                {
                    player->Advance(dt);
                }
                const SimState after = player->GetState();
                if(after == SimState::FAILED || (!playerOptions.Loop && after == SimState::FINISHED))
                {
                    break;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }

            std::signal(SIGINT, prevInt);
            std::signal(SIGTERM, prevTerm);

            const SimState finalState = player->GetState();
            const double finalTime = player->GetTime();
            const uint64_t finalSteps = player->GetStepCount();
            const std::string failure = player->GetFailure();
            const std::vector<OutputStatus> outputs = player->GetOutputStatuses();
            // Explicitly stop before reporting/exiting so File, Socket, MQTT and ROS 2 sinks flush and disconnect cleanly.
            player->Stop();

            std::cout << "msim-runtime finished: " << info.Name
                      << " state=" << getSimStateName(finalState)
                      << " time=" << formatDouble(finalTime) << "s"
                      << " steps=" << finalSteps << "\n";
            for(const OutputStatus& out : outputs)
            {
                std::cout << "  output '" << out.Name << "' (" << getBlockKindName(out.Kind)
                          << "): sent=" << out.Sent
                          << " bytes=" << out.Bytes
                          << " dropped=" << out.Dropped << "\n";
            }
            std::cout.flush();

            if(finalState == SimState::FAILED)
            {
                std::cerr << "msim-runtime: " << failure << std::endl;
                return ExitRunFailed;
            }
            return ExitOk;
        }

        // The frames: with a window until it is closed (or for --frames N frames), headless for N frames,
        // or headless real-time console runner when visualization is disabled.
        int32_t play(const RuntimeOptions& options, const std::shared_ptr<PackReader>& pack, std::chrono::steady_clock::time_point programStart, double packOpenMilliseconds)
        {
            PackInfo preInfo;
            PackError kind = PackError::NONE;
            std::string error;
            if(!readPackInfo(*pack, preInfo, kind, error))
            {
                std::cerr << "msim-runtime: " << error << std::endl;
                return getPackExitStatus(kind);
            }
            const bool effectiveVisualization = options.Window || (!options.NoWindow && preInfo.Visualization);
            if(!options.Headless && !effectiveVisualization)
            {
                return runHeadlessRealtime(options, pack, preInfo);
            }

            PlayerOptions playerOptions;
            playerOptions.Paused = options.Paused || preInfo.StartPaused;
            playerOptions.Speed = options.HasSpeed ? options.Speed : preInfo.Speed;
            playerOptions.Loop = options.Loop || (!options.NoLoop && preInfo.Loop);
            playerOptions.Infinite = options.Infinite || (!options.NoInfinite && preInfo.Infinite);
            playerOptions.Record = options.Record || (!options.NoRecord && preInfo.Record);
            playerOptions.AllowExternalOutputs = options.AllowExternalOutputs || (!options.NoExternalOutputs && preInfo.AllowExternalOutputs);
            std::chrono::steady_clock::time_point stage = std::chrono::steady_clock::now();
            // Declared before the application: the layer draws the player's scene until the application is gone.
            const std::unique_ptr<RuntimePlayer> player = RuntimePlayer::Create(pack, playerOptions, kind, error);
            if(player == nullptr)
            {
                std::cerr << "msim-runtime: " << error << std::endl;
                return getPackExitStatus(kind);
            }
            const double sceneLoadMilliseconds = millisecondsSince(stage);
            const PackInfo& info = player->GetInfo();

            std::vector<InjectedEvent> injected;
            if(!options.Inject.empty() && !readInjectedEvents(options.Inject, options.Frames, injected, error))
            {
                std::cerr << "msim-runtime: " << error << std::endl;
                return ExitUsage;
            }

            ApplicationDesc desc;
            desc.Name = info.Title.empty() ? std::string("msim-runtime") : info.Title;
            desc.Headless = options.Headless;
            desc.Width = options.Width != 0 ? options.Width : info.Width;
            desc.Height = options.Height != 0 ? options.Height : info.Height;
            desc.Fullscreen = !options.Headless && (options.Fullscreen || info.Fullscreen);
            desc.EnableValidation = options.Validation;
            // the graphics quality: the command line's preset, else the pack's
            const RenderQuality quality = getQualityPreset(options.HasQuality ? options.Quality : info.Quality);
            desc.VSync = quality.VSync && info.VSync && !options.NoVsync;
            stage = std::chrono::steady_clock::now();
            const std::unique_ptr<Application> application = Application::Create(desc);
            if(application == nullptr)
            {
                std::cerr << "msim-runtime: the " << (options.Headless ? "graphics device" : "window or the graphics device") << " could not be created (the log says why)" << std::endl;
                return ExitRunFailed;
            }
            const double deviceMilliseconds = millisecondsSince(stage);
            // with a window only: headless frames are never capped
            application->SetFrameCap(quality.FrameCap);

            stage = std::chrono::steady_clock::now();
            // A run that cannot start is shown as failed: the status window carries the line.
            player->Start(&application->GetInput());
            if(options.Steps > 0)
            {
                player->Step(options.Steps);
            }
            const double runStartMilliseconds = millisecondsSince(stage);

            PlayerLayerOptions layerOptions;
            layerOptions.Hud = options.Hud || (!options.NoHud && info.Hud);
            layerOptions.Controls = options.Controls || (!options.NoControls && info.Controls);
            layerOptions.AllowCameraControl = info.AllowCameraControl;
            layerOptions.UseCamera = options.HasCamera;
            layerOptions.Camera = options.Camera;
            layerOptions.Mechanism = options.HasMechanism ? options.Mechanism : info.Mechanism;
            layerOptions.Quality = quality;
            PlayerLayer* layer = static_cast<PlayerLayer*>(application->PushLayer(std::make_unique<PlayerLayer>(*application, *player, layerOptions)));

            int32_t status = ExitOk;
            uint32_t frames = 0;
            uint64_t nextEvent = 0;
            double firstFrameMilliseconds = 0.0;
            double firstFrameDrawMilliseconds = 0.0;
            double frameSum = 0.0;
            double frameMax = 0.0;
            uint32_t slowestFrame = 0;
            // the times of the frames after the first, for their median (at most MaxStatsFrames of them)
            std::vector<double> frameTimes;
            // --frames bounds the loop; without it (a window) it runs until the window is closed.
            while(!application->IsCloseRequested() && (options.Frames == 0 || frames < options.Frames))
            {
                while(nextEvent < injected.size() && injected[nextEvent].Frame <= frames)
                {
                    application->PostEvent(injected[nextEvent].What);
                    ++nextEvent;
                }
                // The screenshot is the last frame.
                if(!options.Screenshot.empty() && frames + 1 == options.Frames)
                {
                    application->RequestCapture();
                }
                stage = std::chrono::steady_clock::now();
                if(!application->RunFrame() || layer->HasRenderFailed())
                {
                    std::cerr << "msim-runtime: frame " << frames << " could not be drawn (the log says why)" << std::endl;
                    status = ExitRunFailed;
                    break;
                }
                const double frameMilliseconds = millisecondsSince(stage);
                if(frames == 0)
                {
                    firstFrameMilliseconds = millisecondsSince(programStart);
                    firstFrameDrawMilliseconds = frameMilliseconds;
                }
                else
                {
                    frameSum += frameMilliseconds;
                    if(!options.Stats.empty() && frameTimes.size() < MaxStatsFrames)
                    {
                        frameTimes.push_back(frameMilliseconds);
                    }
                    if(frameMilliseconds > frameMax)
                    {
                        frameMax = frameMilliseconds;
                        slowestFrame = frames;
                    }
                }
                ++frames;
            }

            if(status == ExitOk && !options.Screenshot.empty())
            {
                const Image* capture = application->GetCapture();
                if(capture == nullptr)
                {
                    std::cerr << "msim-runtime: no frame was captured for the screenshot (the window was closed before frame " << options.Frames << ")" << std::endl;
                    status = ExitRunFailed;
                }
                else if(!writePng(options.Screenshot, *capture))
                {
                    std::cerr << "msim-runtime: the screenshot '" << options.Screenshot << "' could not be written" << std::endl;
                    status = ExitRunFailed;
                }
            }
            if(!options.Stats.empty())
            {
                // Measurements of this run on this machine: information, never part of a result.
                Json stats = Json::object();
                stats["pack_open_ms"] = packOpenMilliseconds;
                stats["scene_load_ms"] = sceneLoadMilliseconds;
                stats["device_ms"] = deviceMilliseconds;
                stats["run_start_ms"] = runStartMilliseconds;
                // from the start of the program to the end of its first frame, and that frame alone
                stats["first_frame_ms"] = firstFrameMilliseconds;
                stats["first_frame_draw_ms"] = firstFrameDrawMilliseconds;
                stats["frames"] = frames;
                // of the frames after the first; the slowest of them and which it was (counted from 0)
                stats["frame_ms_mean"] = frames > 1 ? frameSum / static_cast<double>(frames - 1) : 0.0;
                stats["frame_ms_max"] = frameMax;
                // of the first MaxStatsFrames frames after the first
                std::sort(frameTimes.begin(), frameTimes.end());
                stats["frame_ms_median"] = frameTimes.empty() ? 0.0 : frameTimes[frameTimes.size() / 2];
                stats["quality"] = std::string(getQualityPresetName(options.HasQuality ? options.Quality : info.Quality));
                // what the frames were drawn with (the layer's quality: the preset above, as the program applied it)
                stats["drawn_resolution_scale"] = layer->GetQuality().ResolutionScale;
                stats["drawn_anti_aliasing"] = std::string(getAntiAliasingName(layer->GetQuality().Aa));
                stats["width"] = application->GetWidth();
                stats["height"] = application->GetHeight();
                stats["frame_max_index"] = slowestFrame;
                std::string text;
                if(!formatJson(stats, JsonStyle::PRETTY, text) || !writeTextFile(options.Stats, text + "\n"))
                {
                    std::cerr << "msim-runtime: the statistics '" << options.Stats << "' could not be written" << std::endl;
                    status = status == ExitOk ? ExitRunFailed : status;
                }
            }
            if(player->GetState() == SimState::FAILED)
            {
                std::cerr << "msim-runtime: " << player->GetFailure() << std::endl;
                status = ExitRunFailed;
            }
            application->GetDeviceManager().WaitIdle();
            const uint64_t validationMessages = application->GetDeviceManager().GetValidationMessageCount();
            if(validationMessages != 0)
            {
                std::cerr << "msim-runtime: " << validationMessages << " validation messages during the run" << std::endl;
                status = status == ExitOk ? ExitRunFailed : status;
            }
            return status;
        }
    }

    int32_t getPackExitStatus(PackError error)
    {
        switch(error)
        {
        case PackError::NONE:
            return ExitOk;
        case PackError::MISSING:
            return ExitNoPack;
        case PackError::TRUNCATED:
            return ExitTruncated;
        case PackError::NOT_A_PACK:
            return ExitNotAPack;
        case PackError::VERSION:
            return ExitVersion;
        case PackError::CORRUPT:
            return ExitCorrupt;
        case PackError::LIMIT:
            return ExitLimit;
        case PackError::IO:
            return ExitIo;
        }
        return ExitCorrupt;
    }

    bool parseRuntimeOptions(const std::vector<std::string>& arguments, RuntimeOptions& options, std::string& message)
    {
        options = RuntimeOptions();
        std::string speed;
        std::string verifySeconds;
        std::string camera;
        std::string mechanism;
        std::string quality;
        ArgParser parser("msim-runtime", "Plays an exported msim scene: msim-runtime [PACK] [options]");
        parser.AddString("pack", "FILE", "the pack to play (.msimpak); the same as giving it as PACK", options.Pack);
        parser.AddFlag("headless", "run without a window (needs --frames, --verify, --info or --licenses)", options.Headless);
        parser.AddUint("frames", "N", "exit after N frames", options.Frames);
        parser.AddString("screenshot", "FILE", "write the last frame as a PNG file (needs --frames)", options.Screenshot);
        parser.AddFlag("verify", "run the scene to its end without a graphics device and print what identifies its results", options.Verify);
        parser.AddString("save-results", "FILE", "with --verify: write the results file (.msimres) of the run", options.SaveResults);
        parser.AddString("verify-seconds", "S", "with --verify: the longest the run may take, in seconds (default 3600, at most 604800)", verifySeconds);
        parser.AddUint("width", "PIXELS", "width of the window or of the offscreen frame (default: the pack's)", options.Width);
        parser.AddUint("height", "PIXELS", "height of the window or of the offscreen frame (default: the pack's)", options.Height);
        parser.AddFlag("hud", "show the status window at start", options.Hud);
        parser.AddFlag("no-hud", "do not show the status window at start", options.NoHud);
        parser.AddFlag("window", "open a 3D visualization window (overrides a pack exported without visualization)", options.Window);
        parser.AddFlag("no-window", "run headless in real time without creating a window or graphics device", options.NoWindow);
        parser.AddFlag("controls", "show the interactive bottom playback controls bar", options.Controls);
        parser.AddFlag("no-controls", "hide the interactive bottom playback controls bar", options.NoControls);
        parser.AddFlag("loop", "automatically restart the simulation when it reaches end_time (always off with --verify)", options.Loop);
        parser.AddFlag("no-loop", "stop at end_time instead of looping", options.NoLoop);
        parser.AddFlag("infinite", "run continuously without stopping at end_time (always off with --verify)", options.Infinite);
        parser.AddFlag("no-infinite", "stop at end_time even if the pack was exported in infinite mode", options.NoInfinite);
        parser.AddFlag("record", "record frames and contact events (always on with --verify)", options.Record);
        parser.AddFlag("no-record", "disable recording for O(1) memory while physics, blocks and external outputs keep running", options.NoRecord);
        parser.AddFlag("fullscreen", "open borderless fullscreen on the primary monitor", options.Fullscreen);
        parser.AddFlag("no-vsync", "disable vertical sync", options.NoVsync);
        parser.AddFlag("paused", "start paused", options.Paused);
        parser.AddString("speed", "X", "simulated seconds per second at start (default: the pack's)", speed);
        parser.AddUint("steps", "N", "headless: take N steps before the first frame and stay paused", options.Steps);
        parser.AddString("camera", "NUMBERS", "look through the free camera: yaw,pitch,distance,tx,ty,tz[,fov][,orthographic|perspective] (the numbers and the projection of the editor's view.get)", camera);
        parser.AddString("mechanism", "MODE", "draw the mechanism: meshes (body meshes + fallback shapes), shapes (simplified lit bars, joints, coils), wires (links and glyphs), both, off, or auto - meshes if a body has no mesh (default: the pack's; on is wires)", mechanism);
        parser.AddString("quality", "PRESET", "the graphics quality: low, medium, high or ultra (shadows, ambient occlusion, anti-aliasing, resolution scale, frame cap; default: the pack's)", quality);
        parser.AddString("inject", "FILE", "headless: input events by frame, one per line (below)", options.Inject);
        parser.AddFlag("info", "print the pack's description and entries, check every checksum, and exit", options.Info);
        parser.AddFlag("licenses", "print the notices of the third-party code in this program and exit", options.Licenses);
        parser.AddFlag("validation", "ask for Vulkan validation; the exit status is 1 if it reports anything", options.Validation);
        parser.AddString("stats", "FILE", "headless: write timings (pack, scene, device, first frame, frame times) as JSON", options.Stats);
        parser.AddFlag("allow-external-outputs", "allow external signal output blocks to write outside the pack (off by default unless enabled in pack, always off with --verify)", options.AllowExternalOutputs);
        parser.AddFlag("no-external-outputs", "disable external signal output blocks even if enabled in the pack", options.NoExternalOutputs);
        parser.AddFlag("version", "print the version and exit", options.ShowVersion);
        parser.AddFlag("help", "print this text and exit", options.ShowHelp);

        message.clear();
        if(!parser.Parse(arguments))
        {
            message = parser.GetError();
            return false;
        }
        if(options.ShowHelp)
        {
            message = parser.GetHelp() + std::string(HelpTail);
            return true;
        }
        if(options.ShowVersion)
        {
            return true;
        }
        if(parser.GetPositional().size() > 1)
        {
            message = "unexpected argument '" + parser.GetPositional()[1] + "': one pack is played";
            return false;
        }
        if(!parser.GetPositional().empty())
        {
            if(!options.Pack.empty())
            {
                message = "the pack is given twice: as '" + parser.GetPositional().front() + "' and with --pack";
                return false;
            }
            options.Pack = parser.GetPositional().front();
            if(options.Pack.empty())
            {
                message = "the pack's file name is empty";
                return false;
            }
        }
        if(options.Hud && options.NoHud)
        {
            message = "--hud and --no-hud exclude each other";
            return false;
        }
        if(options.Window && options.NoWindow)
        {
            message = "--window and --no-window exclude each other";
            return false;
        }
        if(options.Controls && options.NoControls)
        {
            message = "--controls and --no-controls exclude each other";
            return false;
        }
        if(options.Loop && options.NoLoop)
        {
            message = "--loop and --no-loop exclude each other";
            return false;
        }
        if(options.Infinite && options.NoInfinite)
        {
            message = "--infinite and --no-infinite exclude each other";
            return false;
        }
        if(options.Record && options.NoRecord)
        {
            message = "--record and --no-record exclude each other";
            return false;
        }
        if(options.AllowExternalOutputs && options.NoExternalOutputs)
        {
            message = "--allow-external-outputs and --no-external-outputs exclude each other";
            return false;
        }
        const uint32_t modes = (options.Verify ? 1u : 0u) + (options.Info ? 1u : 0u) + (options.Licenses ? 1u : 0u);
        if(modes > 1)
        {
            message = "--verify, --info and --licenses exclude each other";
            return false;
        }
        if(!options.SaveResults.empty() && !options.Verify)
        {
            message = "--save-results needs --verify: the results are those of the run to its end";
            return false;
        }
        if(!verifySeconds.empty())
        {
            if(!options.Verify)
            {
                message = "--verify-seconds needs --verify";
                return false;
            }
            if(!parseNumber(verifySeconds, options.VerifySeconds) || !(options.VerifySeconds > 0.0) || options.VerifySeconds > MaxVerifySeconds)
            {
                message = "--verify-seconds must be a number greater than 0 and at most " + formatDouble(MaxVerifySeconds);
                return false;
            }
        }
        if(modes == 1)
        {
            if(options.Frames != 0 || !options.Screenshot.empty() || !options.Inject.empty() || !options.Stats.empty() || options.Steps != 0)
            {
                message = std::string(options.Verify ? "--verify" : options.Info ? "--info"
                                                                                 : "--licenses")
                          + " draws no frames: --frames, --screenshot, --inject, --stats and --steps cannot be given with it";
                return false;
            }
            return true;
        }
        if(options.Headless && options.Frames == 0)
        {
            message = "--headless needs --frames N (N > 0), --verify, --info or --licenses: without a window nothing else ends the run";
            return false;
        }
        if(options.Frames > MaxFrames)
        {
            message = "--frames must be at most " + std::to_string(MaxFrames);
            return false;
        }
        if(!options.Screenshot.empty() && options.Frames == 0)
        {
            message = "--screenshot needs --frames N (N > 0): the screenshot is the last frame";
            return false;
        }
        if(!options.Headless && (!options.Inject.empty() || !options.Stats.empty() || options.Steps != 0))
        {
            message = "--inject, --stats and --steps need --headless";
            return false;
        }
        if((options.Width != 0 && (options.Width < MinSize || options.Width > MaxSize)) || (options.Height != 0 && (options.Height < MinSize || options.Height > MaxSize)))
        {
            message = "--width and --height must be between " + std::to_string(MinSize) + " and " + std::to_string(MaxSize);
            return false;
        }
        if(!speed.empty())
        {
            if(!parseNumber(speed, options.Speed) || options.Speed < MinSimSpeed || options.Speed > MaxSimSpeed)
            {
                message = "--speed must be a number between " + formatDouble(MinSimSpeed) + " and " + formatDouble(MaxSimSpeed);
                return false;
            }
            options.HasSpeed = true;
        }
        if(!camera.empty())
        {
            if(!parseCamera(camera, options.Camera, message))
            {
                return false;
            }
            options.HasCamera = true;
        }
        if(!mechanism.empty())
        {
            if(!parseMechanismMode(mechanism, options.Mechanism))
            {
                message = "--mechanism must be auto, off, meshes, shapes, wires or both";
                return false;
            }
            options.HasMechanism = true;
        }
        if(!quality.empty())
        {
            if(!parseQualityPreset(quality, options.Quality))
            {
                message = "--quality must be low, medium, high or ultra";
                return false;
            }
            options.HasQuality = true;
        }
        return true;
    }

    std::string getVersionLine()
    {
        return "msim-runtime " + getVersion() + " (msim-core v" + getMsimCoreVersion() + ")";
    }

    PackError findOwnPack(const std::filesystem::path& program, PackLocation& location, std::string& error)
    {
        location = PackLocation();
        const TrailerStatus trailer = findAppendedPack(program, location.Offset, location.Size, error);
        if(trailer == TrailerStatus::FOUND)
        {
            location.Found = true;
            return PackError::NONE;
        }
        if(trailer == TrailerStatus::DAMAGED)
        {
            return PackError::CORRUPT;
        }
        if(trailer == TrailerStatus::IO)
        {
            return PackError::IO;
        }
        // No trailer. A program file that is longer than its ELF headers say had something appended that lost
        // its end; a file that is no ELF program (0) says nothing.
        std::error_code code;
        const uint64_t fileSize = std::filesystem::file_size(program, code);
        const uint64_t programEnd = getProgramEnd(program);
        if(!code && programEnd != 0 && fileSize > programEnd)
        {
            error = program.generic_string() + ": the file is truncated: " + std::to_string(fileSize - programEnd) + " bytes follow the program (which ends at byte " + std::to_string(programEnd) + "), and they do not end with the trailer that locates a pack";
            return PackError::TRUNCATED;
        }
        return PackError::NONE;
    }

    bool parseInjectedEvents(std::string_view text, uint32_t frames, std::vector<InjectedEvent>& events, std::string& error)
    {
        events.clear();
        uint32_t lineNumber = 0;
        uint64_t position = 0;
        while(position < text.size())
        {
            const uint64_t newline = text.find('\n', position);
            const std::string_view line = text.substr(position, newline == std::string_view::npos ? std::string_view::npos : newline - position);
            position = newline == std::string_view::npos ? text.size() : newline + 1;
            ++lineNumber;
            if(lineNumber > MaxInjectLines)
            {
                error = "more than " + std::to_string(MaxInjectLines) + " lines";
                return false;
            }
            const uint64_t first = line.find_first_not_of(" \t\r");
            if(first == std::string_view::npos || line[first] == '#')
            {
                continue;
            }
            InjectedEvent event;
            std::string what;
            if(!parseInjectedLine(line, frames, event, what))
            {
                error = "line " + std::to_string(lineNumber) + ": " + what;
                return false;
            }
            events.push_back(event);
        }
        std::stable_sort(events.begin(), events.end(), [](const InjectedEvent& a, const InjectedEvent& b)
                         {
                             return a.Frame < b.Frame;
                         });
        return true;
    }

    int32_t runtimeMain(const std::vector<std::string>& arguments, const std::filesystem::path& program)
    {
        const std::chrono::steady_clock::time_point programStart = std::chrono::steady_clock::now();
        RuntimeOptions options;
        std::string message;
        if(!parseRuntimeOptions(arguments, options, message))
        {
            std::cerr << "msim-runtime: " << message << std::endl;
            std::cerr << "Try 'msim-runtime --help'." << std::endl;
            return ExitUsage;
        }
        if(options.ShowHelp)
        {
            std::cout << message;
            return ExitOk;
        }
        if(options.ShowVersion)
        {
            std::cout << getVersionLine() << std::endl;
            return ExitOk;
        }
        // The program's file under its real name (the link /proc/self/exe resolved), so that messages name the
        // file the user has; where it cannot be resolved the file is opened as it was given.
        std::error_code code;
        std::filesystem::path own = std::filesystem::canonical(program, code);
        if(code)
        {
            own = program;
        }
        const FoundPack found = findPack(options, own);
        if(options.Licenses)
        {
            // the notices are printed whatever became of the pack: they belong to the program
            return printLicenses(found.Pack.get());
        }
        if(found.Pack == nullptr)
        {
            std::cerr << "msim-runtime: " << found.Error << std::endl;
            if(found.Status == ExitUsage)
            {
                std::cerr << "Try 'msim-runtime --help'." << std::endl;
            }
            return found.Status;
        }
        const double packOpenMilliseconds = millisecondsSince(programStart);
        if(options.Info)
        {
            return printInfo(*found.Pack);
        }
        if(options.Verify)
        {
            return verify(options, found.Pack);
        }
        return play(options, found.Pack, programStart, packOpenMilliseconds);
    }
}
