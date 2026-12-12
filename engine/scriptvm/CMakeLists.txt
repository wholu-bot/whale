# Interim ABI-bridge implementation: restored C++ sources serve as the
# compatibility shim while the Rust scriptvm crate (src/*.rs, Cargo.toml) is
# bridged in module by module. Bridged slices so far: deserialize_program
# (Rust decodes+verifies, C++ pulls the plain data back) and
# verify_program/serialize_program/disassemble_program/validation_input_hash
# (C++ ingests its Program through the builder ABI, Rust verifies/
# serializes/disassembles/hashes;
# ingest failure falls back to the reference). The reference C++
# implementations in Bytecode.cpp stay compiled as the OFF path and
# readability oracle. See engine/safety/CMakeLists.txt for the Corrosion
# pattern this mirrors.
option(WHALE_SCRIPTVM_RUST_BRIDGE "decode and verify Elan bytecode through the Rust staticlib bridge" ON)
# Elan: lexer, parser, type checker, bytecode compiler, stack VM, disassembler,
# versioned .whalebc serializer, host registry and hot reload. Graphics-free and
# deterministic; depends only on whale_core.
add_library(whale_scriptvm STATIC
    src/Bytecode.cpp
    src/Compiler.cpp
    src/Host.cpp
    src/HotReload.cpp
    src/Lexer.cpp
    src/Parser.cpp
    src/Types.cpp
    src/VM.cpp
)

target_include_directories(whale_scriptvm PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_compile_features(whale_scriptvm PUBLIC cxx_std_${WHALE_CXX_STANDARD})

target_link_libraries(whale_scriptvm PUBLIC whale_core)

if(WHALE_SCRIPTVM_RUST_BRIDGE)
    if(APPLE)
        if(CMAKE_OSX_ARCHITECTURES STREQUAL "arm64")
            set(Rust_CARGO_TARGET aarch64-apple-darwin CACHE STRING "Rust target triple" FORCE)
        elseif(CMAKE_OSX_ARCHITECTURES STREQUAL "x86_64")
            set(Rust_CARGO_TARGET x86_64-apple-darwin CACHE STRING "Rust target triple" FORCE)
        elseif(CMAKE_OSX_ARCHITECTURES MATCHES ";")
            message(FATAL_ERROR
                "The Rust scriptvm bridge must be configured for one macOS architecture at a time. "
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
        CRATES whale-scriptvm
        CRATE_TYPES staticlib
        FLAGS --locked
    )
    target_link_libraries(whale_scriptvm PRIVATE whale_scriptvm_rust-static)
    target_compile_definitions(whale_scriptvm PRIVATE WHALE_SCRIPTVM_RUST_BRIDGE=1)
else()
    target_compile_definitions(whale_scriptvm PRIVATE WHALE_SCRIPTVM_RUST_BRIDGE=0)
endif()

if(MSVC)
    target_compile_options(whale_scriptvm PRIVATE /W4 /permissive- /Zc:__cplusplus /utf-8)
else()
    target_compile_options(whale_scriptvm PRIVATE -Wall -Wextra -Wpedantic -Werror)
endif()

# FFI smoke test for the bridge slice: serializes a program through the C++
# API, deserializes it back (through Rust when the bridge is on), and checks
# the plain data plus the failure cases. Built only with the bridge so the
# OFF build stays Rust-free.
if(WHALE_SCRIPTVM_RUST_BRIDGE)
    enable_testing()
    add_executable(whale_scriptvm_rust_smoke
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/ffi_smoke.cpp
    )
    target_link_libraries(whale_scriptvm_rust_smoke PRIVATE whale_scriptvm)
    add_test(NAME whale_scriptvm_rust_ffi COMMAND whale_scriptvm_rust_smoke)
endif()
