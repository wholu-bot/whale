# Rust host tool: whale_packer (obfuscating packer for data payloads).
#
# Process-level tool like whale_asset_audit: it does not link any engine
# library, and no engine target depends on it. Enable with
# WHALE_BUILD_RUST_TOOLS (default ON when cargo is present).

find_program(WHALE_CARGO_EXECUTABLE cargo)
if(NOT WHALE_CARGO_EXECUTABLE)
    message(STATUS "cargo not found; skipping Rust host tools (WHALE_BUILD_RUST_TOOLS=ON)")
    return()
endif()

if(CMAKE_CROSSCOMPILING OR CMAKE_CXX_COMPILER_TARGET MATCHES "aarch64|arm64")
    message(STATUS "cross-compiling; skipping host-only Rust tools")
    return()
endif()

set(WHALE_RUST_TARGET_DIR "${CMAKE_BINARY_DIR}/rust")
set(WHALE_RUST_PACKER_BINARY
    "${WHALE_RUST_TARGET_DIR}/release/whale_packer${CMAKE_EXECUTABLE_SUFFIX}")
set(WHALE_RUST_PACKER_OUTPUT
    "${CMAKE_RUNTIME_OUTPUT_DIRECTORY}/whale_packer${CMAKE_EXECUTABLE_SUFFIX}")

file(GLOB_RECURSE WHALE_RUST_PACKER_SOURCES CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/src/*.rs"
)

add_custom_command(
    OUTPUT "${WHALE_RUST_PACKER_OUTPUT}"
    COMMAND ${CMAKE_COMMAND} -E env
        "CARGO_TARGET_DIR=${WHALE_RUST_TARGET_DIR}"
        "${WHALE_CARGO_EXECUTABLE}" build
            --release
            --mutex=blocking
            --manifest-path "${CMAKE_CURRENT_SOURCE_DIR}/Cargo.toml" -p whale-packer
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        "${WHALE_RUST_PACKER_BINARY}"
        "${WHALE_RUST_PACKER_OUTPUT}"
    DEPENDS
        ${WHALE_RUST_PACKER_SOURCES}
        "${CMAKE_SOURCE_DIR}/Cargo.toml"
    COMMENT "Building Rust packer (whale_packer)"
    VERBATIM
)

add_custom_target(whale_packer ALL DEPENDS "${WHALE_RUST_PACKER_OUTPUT}")
