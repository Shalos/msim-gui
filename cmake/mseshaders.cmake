# Shader compilation and embedding.
#
# GLSL sources are compiled to SPIR-V at build time by the glslang compiler built from external/glslang (target
# glslang-standalone, optimizer off) and embedded into the target as constant data. No Vulkan SDK is needed.

set(MSE_EMBED_SPIRV_SCRIPT "${CMAKE_CURRENT_LIST_DIR}/embedspirv.cmake")

# mse_add_shaders(<target> NAME <name> SOURCES <file>... [INCLUDES <file>...])
# Compiles each file (stage from the extension: .vert, .frag, .comp, ...) and adds a generated source file to
# <target> that defines
#     std::span<const mse::EmbeddedShader> mse::embedded::<name>();
# declared in the generated header "<name>.h" (on the target's private include path). Each entry is named after its
# source file without directory, e.g. "imgui.vert". Pass the span to mse::ShaderLibrary::AddEmbedded.
# INCLUDES lists files that the sources pull in with #include "<file>" (GL_GOOGLE_include_directive; looked up in
# the directory of the including source): they are not compiled on their own, and a change of one recompiles every
# source.
function(mse_add_shaders target)
    cmake_parse_arguments(PARSE_ARGV 1 ARG "" "NAME" "SOURCES;INCLUDES")
    if(NOT ARG_NAME OR NOT ARG_SOURCES)
        message(FATAL_ERROR "mse_add_shaders: NAME and SOURCES are required")
    endif()

    set(outputDir "${CMAKE_CURRENT_BINARY_DIR}/shaders/${ARG_NAME}")
    set(spirvFiles "")
    set(shaderNames "")
    set(includePaths "")
    foreach(include IN LISTS ARG_INCLUDES)
        cmake_path(ABSOLUTE_PATH include BASE_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}" OUTPUT_VARIABLE includePath)
        list(APPEND includePaths "${includePath}")
    endforeach()
    foreach(source IN LISTS ARG_SOURCES)
        cmake_path(ABSOLUTE_PATH source BASE_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}" OUTPUT_VARIABLE sourcePath)
        cmake_path(GET sourcePath FILENAME shaderName)
        cmake_path(GET sourcePath PARENT_PATH sourceDir)
        set(spirvFile "${outputDir}/${shaderName}.spv")
        add_custom_command(
            OUTPUT "${spirvFile}"
            COMMAND "${CMAKE_COMMAND}" -E make_directory "${outputDir}"
            COMMAND glslang-standalone -V --target-env vulkan1.3 --quiet "-I${sourceDir}" -o "${spirvFile}" "${sourcePath}"
            DEPENDS "${sourcePath}" ${includePaths} glslang-standalone
            COMMENT "Compiling shader ${shaderName}"
            VERBATIM
        )
        list(APPEND spirvFiles "${spirvFile}")
        list(APPEND shaderNames "${shaderName}")
    endforeach()

    set(generatedSource "${outputDir}/${ARG_NAME}.cpp")
    set(generatedHeader "${outputDir}/${ARG_NAME}.h")
    add_custom_command(
        OUTPUT "${generatedSource}" "${generatedHeader}"
        COMMAND "${CMAKE_COMMAND}"
            "-DNAME=${ARG_NAME}"
            "-DSHADER_NAMES=${shaderNames}"
            "-DSPIRV_FILES=${spirvFiles}"
            "-DOUTPUT_SOURCE=${generatedSource}"
            "-DOUTPUT_HEADER=${generatedHeader}"
            -P "${MSE_EMBED_SPIRV_SCRIPT}"
        DEPENDS ${spirvFiles} "${MSE_EMBED_SPIRV_SCRIPT}"
        COMMENT "Embedding shaders ${ARG_NAME}"
        VERBATIM
    )
    target_sources(${target} PRIVATE "${generatedSource}")
    target_include_directories(${target} PRIVATE "${outputDir}")
endfunction()

set(MSE_EMBED_FILES_SCRIPT "${CMAKE_CURRENT_LIST_DIR}/embedfiles.cmake")

# mse_embed_files(<target> NAME <name> FILES <identifier> <file> [<identifier> <file>]...)
# Embeds files byte for byte, as the shaders are embedded: adds a generated source file to <target> that defines, for
# every pair,
#     std::span<const uint8_t> mse::embedded::<identifier>();
# declared in the generated header "<name>.h" (on the target's private include path). For data the program must have
# without reading a file at run time: the fonts of the user interface (assets/fonts).
function(mse_embed_files target)
    cmake_parse_arguments(PARSE_ARGV 1 ARG "" "NAME" "FILES")
    list(LENGTH ARG_FILES fileArguments)
    math(EXPR odd "${fileArguments} % 2")
    if(NOT ARG_NAME OR fileArguments EQUAL 0 OR NOT odd EQUAL 0)
        message(FATAL_ERROR "mse_embed_files: NAME and FILES <identifier> <file> ... are required")
    endif()
    set(outputDir "${CMAKE_CURRENT_BINARY_DIR}/embedded/${ARG_NAME}")
    set(dataNames "")
    set(dataFiles "")
    math(EXPR last "${fileArguments} - 1")
    foreach(index RANGE 0 ${last} 2)
        math(EXPR next "${index} + 1")
        list(GET ARG_FILES ${index} dataName)
        list(GET ARG_FILES ${next} dataFile)
        cmake_path(ABSOLUTE_PATH dataFile BASE_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}" OUTPUT_VARIABLE dataPath)
        list(APPEND dataNames "${dataName}")
        list(APPEND dataFiles "${dataPath}")
    endforeach()
    set(generatedSource "${outputDir}/${ARG_NAME}.cpp")
    set(generatedHeader "${outputDir}/${ARG_NAME}.h")
    add_custom_command(
        OUTPUT "${generatedSource}" "${generatedHeader}"
        COMMAND "${CMAKE_COMMAND}" -E make_directory "${outputDir}"
        COMMAND "${CMAKE_COMMAND}"
            "-DNAME=${ARG_NAME}"
            "-DDATA_NAMES=${dataNames}"
            "-DDATA_FILES=${dataFiles}"
            "-DOUTPUT_SOURCE=${generatedSource}"
            "-DOUTPUT_HEADER=${generatedHeader}"
            -P "${MSE_EMBED_FILES_SCRIPT}"
        DEPENDS ${dataFiles} "${MSE_EMBED_FILES_SCRIPT}"
        COMMENT "Embedding files ${ARG_NAME}"
        VERBATIM
    )
    target_sources(${target} PRIVATE "${generatedSource}")
    target_include_directories(${target} PRIVATE "${outputDir}")
endfunction()
