# Graphics-independent editor automation: JSON-RPC command layer and loopback
# transport. The host owns a SceneDocument and pumps requests on its main
# thread; nothing here includes RHI, renderer, or UI headers.
add_library(whale_automation STATIC
    src/AutomationClient.cpp
    src/AutomationServer.cpp
    src/AutomationSession.cpp
    # The session's concern-split units (module-layout split lane): the helper
    # namespace lives in src/AutomationSessionSupport.h, and the 39 member
    # definitions moved into these five units.
    src/AutomationSessionIo.cpp
    src/AutomationSessionJson.cpp
    src/AutomationSessionEntities.cpp
    src/AutomationSessionPie.cpp
    src/AutomationSessionDispatch.cpp
    src/LightComponent.cpp
    # Interim ABI-bridge implementation of the JSON DOM (Rust port in src/lib.rs).
    src/Json.cpp
)

target_include_directories(whale_automation PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(whale_automation PUBLIC
    whale_core
    whale_scene
    whale_asset
    whale_editor_core
    whale_diagnostics
)

# Interim ABI-bridge slice: Json::parse/dump and the strict-integer switch
# delegate to the Rust staticlib (src/ffi.rs) when enabled; the reference
# implementations in src/Json.cpp stay the OFF path and fallback. See
# engine/scriptvm/CMakeLists.txt for the Corrosion pattern this mirrors.
option(WHALE_AUTOMATION_RUST_BRIDGE "decode/encode automation JSON through the Rust staticlib bridge" ON)

if(WHALE_AUTOMATION_RUST_BRIDGE)
    if(APPLE)
        if(CMAKE_OSX_ARCHITECTURES STREQUAL "arm64")
            set(Rust_CARGO_TARGET aarch64-apple-darwin CACHE STRING "Rust target triple" FORCE)
        elseif(CMAKE_OSX_ARCHITECTURES STREQUAL "x86_64")
            set(Rust_CARGO_TARGET x86_64-apple-darwin CACHE STRING "Rust target triple" FORCE)
        elseif(CMAKE_OSX_ARCHITECTURES MATCHES ";")
            message(FATAL_ERROR
                "The Rust automation bridge must be configured for one macOS architecture at a time. "
                "Configure arm64 and x86_64 builds separately.")
        endif()
    endif()

    include(FetchContent)
    FetchContent_Declare(
        Corrosion
        GIT_REPOSITORY https://github.com/corrosion-rs/corrosion.git
        GIT_TAG v0.5.2
        GIT_SHALLOW TRUE
    )
    FetchContent_MakeAvailable(Corrosion)

    corrosion_import_crate(
        MANIFEST_PATH "${PROJECT_SOURCE_DIR}/Cargo.toml"
        CRATES whale-json
        CRATE_TYPES staticlib
        FLAGS --locked
    )
    target_link_libraries(whale_automation PRIVATE whale_automation_rust-static)
    target_compile_definitions(whale_automation PRIVATE WHALE_AUTOMATION_RUST_BRIDGE=1)
else()
    target_compile_definitions(whale_automation PRIVATE WHALE_AUTOMATION_RUST_BRIDGE=0)
endif()

if(WIN32)
    # Winsock for the loopback transport. PUBLIC because static libraries do not
    # carry their socket dependency into the host link line otherwise.
    target_link_libraries(whale_automation PUBLIC ws2_32)
endif()

if(MSVC)
    target_compile_options(whale_automation PRIVATE /W4 /permissive- /Zc:__cplusplus /utf-8)
else()
    target_compile_options(whale_automation PRIVATE -Wall -Wextra -Wpedantic -Werror)
endif()

# FFI smoke test for the bridge slice: parses and re-dumps a nested document
# through the public C++ API (Rust codec when the bridge is on) and checks
# the DOM shape plus failure cases. Built only with the bridge.
if(WHALE_AUTOMATION_RUST_BRIDGE)
    enable_testing()
    add_executable(whale_automation_rust_smoke
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/ffi_smoke.cpp
    )
    target_link_libraries(whale_automation_rust_smoke PRIVATE whale_automation)
    add_test(NAME whale_automation_rust_ffi COMMAND whale_automation_rust_smoke)
endif()
