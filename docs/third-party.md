# Third-party code

Everything below is a git submodule in `external/`, built from source by `external/CMakeLists.txt`. Nothing in
`external/` is edited. Versions are release tags where the project has them.

| Library | Version | License | Used for | License file | In the exported program |
|---|---|---|---|---|---|
| [GLFW](https://github.com/glfw/glfw) | 3.5.1 | zlib/libpng | window, input, Vulkan surface (windowed mode only) | `external/glfw/LICENSE.md` | yes |
| [NVRHI](https://github.com/NVIDIA-RTX/NVRHI) | commit `bf0bbd9` of `main` (2026-10-28) | MIT | rendering interface over Vulkan, with its validation layer | `external/nvrhi/LICENSE.txt` | yes |
| [Vulkan-Headers](https://github.com/KhronosGroup/Vulkan-Headers) | v1.4.352 | Apache-2.0 OR MIT | Vulkan C and C++ headers (no Vulkan SDK is needed) | `external/Vulkan-Headers/LICENSE.md`, `external/Vulkan-Headers/LICENSES/MIT.txt` | yes |
| [glslang](https://github.com/KhronosGroup/glslang) | 16.6.0 | BSD-3-Clause, with parts under BSD-2-Clause, MIT and Apache-2.0 | build-time compiler GLSL -> SPIR-V; not linked into the programs | `external/glslang/LICENSE.txt` | no |
| [GLM](https://github.com/g-truc/glm) | 1.0.3 | MIT (or The Happy Bunny License) | vector, quaternion and matrix types of the scene (double precision) and of rendering | `external/glm/copying.txt` | yes |
| [EnTT](https://github.com/skypjack/entt) | v3.16.0 | MIT | entity-component registry of the scene | `external/entt/LICENSE` | yes |
| [nlohmann/json](https://github.com/nlohmann/json) | v3.12.0 | MIT | JSON values and parser: model files, command parameters and results, the agent protocol | `external/json/LICENSE.MIT` | yes |
| [stb](https://github.com/nothings/stb) | commit `965c80b` of `master` | MIT or public domain | `stb_image` (PNG and JPEG read: textures, screenshots, golden images), `stb_image_write` (PNG write) | `external/stb/LICENSE` | yes |
| [cgltf](https://github.com/jkuhlmann/cgltf) | v1.15 | MIT | glTF 2.0 parser (`.gltf`, `.glb`) behind the asset module's importer | `external/cgltf/LICENSE` | yes |
| [Dear ImGui](https://github.com/ocornut/imgui) | v1.93.0-docking | MIT | user interface; the platform and renderer back ends are the project's own | `external/imgui/LICENSE.txt` | yes |
| [ImPlot](https://github.com/epezent/implot) | v1.1 | MIT | the plot panels and the frequency analysis (editor) | `external/implot/LICENSE` | no |
| [Jolt Physics](https://github.com/jrouwe/JoltPhysics) | v5.6.0 (commit `e77f175`) | MIT | collision detection: shapes (with the convex hull builder and the triangle mesh tree), the narrow phase (GJK/EPA, supporting faces, contact manifolds) and shape queries (ray cast, overlap, shape cast). Not used: its physics system, constraint solver, broad phase, job system, vehicle and character code (they are in the library and never called; `joltprobe_test` steps a physics system once to keep the reasons measured) | `external/JoltPhysics/LICENSE` | yes |
| [Lua](https://github.com/lua/lua) | v5.4.9 (commit `312b9ef`) | MIT | the scripting language of the engine's script module (`Script` components, `script.run`, `--script`), built as C from the official repository's sources; no binding library | `docs/licenses/lua.txt` | yes |

Assets that are not the project's own: `assets/hdri/kloofendal_48d_partly_cloudy_puresky_1k.hdr`, an environment
panorama from [Poly Haven](https://polyhaven.com/a/kloofendal_48d_partly_cloudy_puresky) by Greg Zaal and Jarod
Guest, CC0 1.0 (public domain), unchanged; `assets/hdri/LICENSE.md` has the details and `tools/fetch_hdri.py`
fetches others. The Radiance `.hdr` reader is the project's own code (`engine/src/asset/hdrimage.cpp`), not
stb's.

Fonts, also not the project's own, all unchanged, with their checksums and sources in `assets/fonts/LICENSE.md`:
`assets/fonts/Inter-Regular.ttf` (the user interface's text, in both programs) and `Inter-SemiBold.ttf` (headers, in
the editor only) from [Inter](https://github.com/rsms/inter) 4.1, SIL Open Font License 1.1
(`assets/fonts/LICENSE-Inter.txt`); `assets/fonts/LiberationMono-Regular.ttf` (the console) from [Liberation
Fonts](https://github.com/liberationfonts/liberation-fonts) 2.1.5, SIL Open Font License 1.1
(`assets/fonts/LICENSE-Liberation.txt`); `assets/fonts/lucide.ttf` (the editor's icons, in the editor only) from
[Lucide](https://lucide.dev) 1.68.0 (npm package `lucide-static`), ISC, with the MIT license for the icons derived from
Feather (`assets/fonts/LICENSE-Lucide.txt`). The files are compiled into the programs at build time
(`mse_embed_files` in `cmake/mseshaders.cmake`): a program reads no font file, and the build downloads nothing. The OFL
allows embedding and redistribution with software; the fonts are not modified, so the reserved font names are not
touched. The exported program (`msim-runtime`) contains Inter Regular and Liberation Mono only, so its notices carry
their licenses and not Lucide's. Dear ImGui's built-in bitmap font (ProggyClean) is still compiled as part of Dear
ImGui but not used.

Not submodules: msim-core and, through it, mathlib are the project's own libraries, fetched by CMake at pinned tags
(`CMakeLists.txt`).

**The notices of an exported program.** The two last columns of the table above, and the table below for what is
in the programs without being a submodule, are read by the build: `cmake/msenotices.cmake` (target `mse_notices`)
takes every row whose last column is `yes` - the library is linked into `mse_engine`, and so into `msim-runtime`
and every exported program - and writes `<build>/generated/THIRD-PARTY-NOTICES.txt`: per library its name,
version, license and address from the row, then the full text of its license files, in the order of the tables.
The text is compiled into the editor, which puts it into every pack (`.msimpak/notices.txt`) and writes it beside
an exported program. A row marked `yes` without a license file, or with one that does not exist, fails the build;
`none` in that column says that the library's sources carry no license file, and the notices then say so.
A license file is a path inside the repository; `${msim_core_SOURCE_DIR}` and `${mathlib_SOURCE_DIR}` stand for the
directories CMake fetched the two libraries into. `docs/licenses/` holds a notice that its library ships only
inside a source file: Lua's, the comment at the end of `external/lua/lua.h` (`export_test` compares them).

| Library | Version | License | Used for | License file | In the exported program |
|---|---|---|---|---|---|
| [Inter](https://github.com/rsms/inter) | 4.1 | SIL Open Font License 1.1 | the text of the user interface: Inter Regular is compiled into the engine, Inter SemiBold into the editor only | `assets/fonts/LICENSE-Inter.txt` | yes |
| [Liberation Fonts](https://github.com/liberationfonts/liberation-fonts) | 2.1.5 | SIL Open Font License 1.1 | the console and text in columns: Liberation Mono is compiled into the engine | `assets/fonts/LICENSE-Liberation.txt` | yes |
| [Lucide](https://lucide.dev) | 1.68.0 | ISC, and MIT for the icons derived from Feather | the editor's icons (toolbars, menus, panels); compiled into the editor only | `assets/fonts/LICENSE-Lucide.txt` | no |
| msim-core | the tag pinned in `CMakeLists.txt` | MIT | the simulation: models, equations of motion, solvers | `${msim_core_SOURCE_DIR}/LICENSE` | yes |
| msim-mathlib | the tag msim-core pins | MIT | vectors, matrices and solvers of msim-core | `${mathlib_SOURCE_DIR}/LICENSE` | yes |
| msim-gui | this repository | MIT | the engine and the runtime program themselves | `LICENSE` | yes |

Notes:

- NVRHI and stb publish no release tags; they are pinned to a commit.
- The viewport's gizmo is the project's own code (`editor/src/gizmo.cpp`), not ImGuizmo: ImGuizmo works on
  single-precision matrices (the scene is double precision, and a snapped drag must give exact multiples of its
  step) and gives its handles no names or rectangles that injected input could aim at. Dear ImGui's test engine
  is not used either (its license is not permissive): the panels record their items themselves.
- The node editor is the project's own canvas (`editor/src/nodepanel.cpp`, `nodegraph.cpp`), not the library
  imgui-node-editor (thedmd), which was a submodule here until the canvas existed: it keeps node positions as
  single-precision `ImVec2` in its own state (and by default in a file `NodeEditor.json`), where the editor's are
  doubles of the document that commands write and undo restores; its view has no setter (only "navigate to
  content"), where the editor's is state behind `node.set_view`; and its nodes, pins and links are integer ids
  without names, where every one of the editor's is an item that `ui.items` lists and injected input aims at.
  The repository holds no node editor library.
- EnTT is at v3.16.0, the newest release of the 3.x line. v4.0.0 exists; moving to it is a change of its own (a major
  version), to be made with the release notes at hand.
- nlohmann/json throws exceptions on misuse. Project code never lets one out: `mse::parseJson` parses without
  exceptions, values are read through the non-throwing helpers of `mse/core/json.h`, and the command dispatcher
  catches whatever a third-party call might still throw (`docs/architecture.md`, "JSON").
- NVRHI can fetch Vulkan-Headers itself. That is switched off (`NVRHI_FETCH_VULKAN_HEADERS OFF`): the build uses the
  `Vulkan-Headers` submodule, at the tag NVRHI would fetch (`v1.4.352`), so the build needs no network access beyond
  the repositories it pins.
- `external/CMakeLists.txt` declares that NVRHI's Vulkan library links NVRHI's common library; NVRHI's own CMake
  leaves that out, which breaks static linking.
- Jolt Physics is built by its own CMake (`external/JoltPhysics/Build`, target `Jolt`: 130 translation units, about
  10 s with 5 jobs) with these settings, each for a reason:
  - every x86 instruction set beyond the baseline off (`USE_SSE4_1`, `USE_SSE4_2`, `USE_AVX`, `USE_AVX2`,
    `USE_AVX512`, `USE_LZCNT`, `USE_TZCNT`, `USE_F16C`, `USE_FMADD`) and `INTERPROCEDURAL_OPTIMIZATION` off: Jolt's
    CMake hands its instruction-set options to every target that links it, and the simulation's results are compared
    bit for bit (`bridge_test`). What is left of that list (`-msse2 -mfpmath=sse -pthread`, which x86-64 does
    anyway) is emptied by `external/CMakeLists.txt`, so no compiler option reaches `mse_engine` through Jolt; the
    configuration stops if an instruction-set definition shows up among Jolt's definitions;
  - `CROSS_PLATFORM_DETERMINISTIC` on: no fused multiply-add, `-ffp-contract=off` inside Jolt, and vector code that
    treats the sign of zero the same everywhere. A GCC Release and a Clang Debug build give the same bits
    (`joltprobe_test` prints them);
  - `DOUBLE_PRECISION` off: the physics module keeps poses in double and hands Jolt numbers local to a pair;
  - `CPP_RTTI_ENABLED` on: project classes derive from Jolt's (collectors, filters) and are compiled with type
    information, which refers to the base class's. Jolt's default (`-fno-rtti`) leaves that out for every class whose
    virtual functions are defined in the library (the shapes, for example), and the link fails as soon as project
    code needs one: a class derived from it, a `dynamic_cast`. The collectors, filters and listeners have inline
    virtual functions only and would link either way - a property of today's headers, not a promise.
    `CPP_EXCEPTIONS_ENABLED` stays off: Jolt throws nothing, and a callback of ours that Jolt calls must not throw
    either;
  - `USE_ASSERTS` off: Jolt's asserts follow `NDEBUG` like the project's own, so they are on in a Debug build, where
    they call the callback the program installs (`JPH::AssertFailed`);
  - debug renderer, profiler, object stream and the compute back ends (`JPH_USE_VK`, `JPH_USE_DX12`, `JPH_USE_MTL`,
    `JPH_USE_CPU_COMPUTE`) off: not used, and the Vulkan one would look for a Vulkan SDK;
  - `OVERRIDE_CXX_FLAGS`, `GENERATE_DEBUG_SYMBOLS`, `ENABLE_ALL_WARNINGS`, `ENABLE_INSTALL` off: the build type's own
    flags, no warnings from third-party code, no install rules. Jolt's tests, samples and viewer are only built when
    Jolt is the top-level project.

  The headers must see the definitions the library was compiled with; they come with the target, and
  `JPH::RegisterTypes` compares them at run time (`joltprobe_test` checks it and the settings above from the using
  side). On x86-64 only: on a processor whose baseline has fused multiply-add the code that includes Jolt's headers
  would need `-ffp-contract=off` as well.
- Lua is built by a block of `external/CMakeLists.txt` (target `lua`, 27 C files, about 2 s), as C:
  - errors are `longjmp`, never C++ exceptions, and the script module is written for that: no object with a
    destructor is alive in project code where Lua can raise (`docs/architecture.md`, "script");
  - left out of the library: `lua.c` (the interpreter), `linit.c` (`luaL_openlibs`) and the libraries a sandboxed
    script never gets - `liolib.c`, `loslib.c`, `loadlib.c`, `ldblib.c`. `io`, `os`, `package` and `debug` are
    not hidden from scripts, their code is not in the programs (`luaprobe_test` checks the symbols);
  - `luai_makeseed`, Lua's hook for the seed of its string hashes, is a constant. The default mixes the time of
    day with addresses, so the order in which `pairs` walks string keys would change from run to run, and with
    it the order of whatever a script does in such a loop; the simulation's results are compared bit for bit;
  - `LUA_USE_POSIX` on Unix (`_longjmp` for protected calls); no other option, so the arithmetic of a script is
    the C compiler's plain double arithmetic;
  - only `lua.h`, `luaconf.h`, `lualib.h` and `lauxlib.h` are on an include path (copied into the build tree):
    Lua's internal headers are next to its sources and must not be reachable.
  sol2 (the C++ binding library) is not used. It compiles without warnings on GCC 15 and Clang 21 in C++20, but
  without exceptions it reports errors by `lua_error` across C++ frames: a probe (a bound function taking a
  `std::string` and a number, called with a wrong second argument) left the converted string undestroyed, and a
  bound function raising with a C++ object alive ran no destructor. With exceptions on it throws inside project
  code, which the project does not allow.
- At run time the programs need a Vulkan loader (`libvulkan.so.1`) and a Vulkan 1.3 driver. Mesa's CPU rasterizer
  lavapipe is enough; the tests run on it.
