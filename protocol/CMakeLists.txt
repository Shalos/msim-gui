# The agent protocol's plumbing, shared by the editor (the server side of the transports), msimctl (the client) and
# the tests: line framing with a bound, base64, and Unix domain sockets. Static library mse_protocol, namespace
# mse::protocol. It depends on nothing but the C++ standard library and POSIX: no engine, no JSON, no graphics, so
# that msimctl links none of them.
# Headers are included as "mse/protocol/<file>.h"; include/mse/protocol is also a private include directory, so a
# .cpp file includes its own header by bare name.
add_library(mse_protocol STATIC)
target_sources(mse_protocol
    PRIVATE
        src/base64.cpp
        src/lineframer.cpp
        src/unixsocket.cpp
    PUBLIC
        FILE_SET HEADERS
        BASE_DIRS include
        FILES
            include/mse/protocol/base64.h
            include/mse/protocol/lineframer.h
            include/mse/protocol/unixsocket.h
)
target_include_directories(mse_protocol PRIVATE include/mse/protocol)
target_compile_features(mse_protocol PUBLIC cxx_std_20)
if(WIN32)
    target_link_libraries(mse_protocol PRIVATE ws2_32 advapi32)
endif()
mse_set_warnings(mse_protocol)

# The JSON helpers of the engine's core (mse/core/json.h) as a library of their own: the one source file, compiled
# again, for programs that speak the protocol without the engine (msimctl). Programs that link mse_engine have the
# same code from there and must not link this one.
add_library(mse_corejson STATIC "${PROJECT_SOURCE_DIR}/engine/src/core/json.cpp")
target_include_directories(mse_corejson PUBLIC "${PROJECT_SOURCE_DIR}/engine/include" PRIVATE "${PROJECT_SOURCE_DIR}/engine/include/mse/core")
target_link_libraries(mse_corejson PUBLIC nlohmann_json)
target_compile_features(mse_corejson PUBLIC cxx_std_20)
mse_set_warnings(mse_corejson)
