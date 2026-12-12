# msim-gui

**msim-gui** is an interactive 2D/3D multibody dynamics editor, real-time standalone scene player, and C/C++ co-simulation SDK powered by [msim-core](https://github.com/Shalos/msim-core) and [msim-mathlib](https://github.com/Shalos/msim-mathlib). Build planar and spatial mechanisms of rigid bodies, joints, drivers, spring-dampers, contacts, signal/control blocks, external output sinks (File, TCP/UDP, MQTT 3.1.1, ROS 2), and Lua scripts — simulate (finite or infinite with toggleable recording), animate, plot, inspect solver matrices, and export standalone executables or embeddable C/C++ CMake SDK libraries.

![msim-editor with a planar slider-crank mechanism](docs/images/window.png)

> Full documentation will be published in a dedicated documentation repository.

## Programs & SDK

| Target | Description |
|---|---|
| `msim-editor` | Interactive GUI editor with 3D Vulkan viewport, model tree, properties inspector, docked Export tab, signal/block connection diagram (including File, TCP/UDP, MQTT, and ROS 2 output sinks), Infinite Play and Record controls, plots, FFT spectrum, solver matrices view, and headless automation (`--stdio`, `--listen`, `--mcp`). |
| `msim-runtime` | Lightweight standalone player embedded into exported scenes (windowed with interactive playback controls HUD & scrubbing, or headless real-time with `--no-window`, Lua scripts, external outputs, and collisions). |
| `msim_sdk` | Pure C99 / C++17+ shared runtime library (`sdk/include/msim_sdk.h`, `msim_sdk.hpp`) for embedding and co-simulating exported `.msimpak` models in external C/C++ applications. |
| `msimctl` | Command-line client for driving a running `msim-editor` over its local socket. |

## Download (Windows)

Prebuilt Windows x64 binaries (including `msim-editor.exe`, `msim-runtime.exe`, `msimctl.exe`, the `sdk/` C/C++ runtime library & headers, bundled examples, and required runtime files) are available on the **[Releases](https://github.com/Shalos/msim-gui/releases)** page.

Requirements to run on Windows:
- Windows 10/11 (x64)
- A Vulkan 1.3-capable GPU driver

## Building from Source

`msim-core` (and `msim-mathlib` through it) are fetched automatically by CMake `FetchContent`. Third-party libraries are tracked as git submodules under `external/`.

```bash
git clone --recursive https://github.com/Shalos/msim-gui.git
cd msim-gui
```

### Linux

Requirements: CMake 3.28+, Ninja, GCC 15+ or Clang 21+ (C++20), Python 3, git, X11/Wayland dev packages for GLFW, and a Vulkan 1.3 driver (or Mesa `lavapipe`). No Vulkan SDK is required.

On Ubuntu/Debian:
```bash
sudo apt install g++ cmake ninja-build git pkg-config python3     libx11-dev libxrandr-dev libxinerama-dev libxcursor-dev libxi-dev     libwayland-dev libwayland-bin libxkbcommon-dev mesa-vulkan-drivers
```

Configure and build:
```bash
cmake --preset linux-release
cmake --build --preset linux-release
```

Run:
```bash
./build-linux-release/editor/msim-editor
```

### Windows

Requirements: Visual Studio 2022 (Desktop development with C++), CMake 3.28+, Ninja, Python 3, and git. No Vulkan SDK is required.

From a **x64 Native Tools Command Prompt for VS 2022**:
```powershell
cmake --preset windows-release
cmake --build --preset windows-release
```

Run:
```powershell
.\build-win-release\editor\msim-editor.exe
```

## License

MIT — see [LICENSE](LICENSE). Third-party libraries, fonts, and assets are listed in [docs/third-party.md](docs/third-party.md).
