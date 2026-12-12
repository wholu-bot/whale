# Interim ABI-bridge implementation: restored C++ sources serve as the
# compatibility shim while the Rust net crate (src/*.rs, Cargo.toml) is
# bridged in. See the root CMakeLists.txt gate option.
add_library(whale_net STATIC
    src/net_packet.cpp
    src/loopback/LoopbackTransport.cpp
    src/connection/NetConnection.cpp
    src/connection/NetHandshake.cpp
    src/connection/NetClient.cpp
    src/connection/NetServer.cpp
    src/replication/NetReplication.cpp
    src/prediction/NetMovement.cpp
    src/prediction/NetPrediction.cpp
    src/prediction/ForcedResimScheduler.cpp
    src/prediction/NetTime.cpp
    src/replication/NetInterest.cpp
    src/replication/NetPriority.cpp
    src/replication/NetSendRate.cpp
    src/replication/NetDormancy.cpp
    src/NetLagCompensation.cpp
    src/NetMetrics.cpp
    src/NetSimMatrix.cpp
    src/NetSoak.cpp
)

target_include_directories(whale_net PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_compile_features(whale_net PUBLIC cxx_std_${WHALE_CXX_STANDARD})

# Networking is graphics-independent. The dependency direction is one-way:
# scene and physics never include a net header.
target_link_libraries(whale_net PUBLIC whale_core whale_scene whale_physics)

# Rust bridge slice (see src/ffi.rs): the NetSoak clock guard object and stats snapshot. See
# engine/scriptvm/CMakeLists.txt for the Corrosion pattern this mirrors.
option(WHALE_NET_RUST_BRIDGE "the NetSoak clock guard object and stats snapshot through the Rust staticlib bridge" ON)

if(WHALE_NET_RUST_BRIDGE)
    if(APPLE)
        if(CMAKE_OSX_ARCHITECTURES STREQUAL "arm64")
            set(Rust_CARGO_TARGET aarch64-apple-darwin CACHE STRING "Rust target triple" FORCE)
        elseif(CMAKE_OSX_ARCHITECTURES STREQUAL "x86_64")
            set(Rust_CARGO_TARGET x86_64-apple-darwin CACHE STRING "Rust target triple" FORCE)
        elseif(CMAKE_OSX_ARCHITECTURES MATCHES ";")
            message(FATAL_ERROR
                "The Rust net bridge must be configured for one macOS architecture at a time. "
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
        CRATES whale-net
        CRATE_TYPES staticlib
        FLAGS --locked
    )
    target_link_libraries(whale_net PRIVATE whale_net_rust-static)
    target_compile_definitions(whale_net PRIVATE WHALE_NET_RUST_BRIDGE=1)
else()
    target_compile_definitions(whale_net PRIVATE WHALE_NET_RUST_BRIDGE=0)
endif()


if(WIN32)
    # GetProcessMemoryInfo for the soak RSS guard.
    target_link_libraries(whale_net PRIVATE psapi)
endif()

if(MSVC)
    target_compile_options(whale_net PRIVATE /W4 /permissive- /Zc:__cplusplus /utf-8)
else()
    target_compile_options(whale_net PRIVATE -Wall -Wextra -Wpedantic -Werror)
endif()

# FFI smoke test for the bridge slice. Built only with the bridge so the
# OFF build stays Rust-free.
if(WHALE_NET_RUST_BRIDGE)
    enable_testing()
    add_executable(whale_net_rust_smoke
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/ffi_smoke.cpp
    )
    target_link_libraries(whale_net_rust_smoke PRIVATE whale_net)
    add_test(NAME whale_net_rust_ffi COMMAND whale_net_rust_smoke)
endif()
