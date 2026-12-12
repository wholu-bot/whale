# Optional obfuscation subsystem for downstream forks.
#
# Nothing in the stock project enables this: WHALE_ENABLE_OBFUSCATION
# defaults OFF in the root CMakeLists. A fork that ships its own engine
# build can turn it on to layer binary protection over the stock build:
#
#   cmake -DWHALE_ENABLE_OBFUSCATION=ON -DWHALE_HARDEN_RELEASE=ON \
#         -DWHALE_PACK_UPX=ON ...
#
# Layers provided here (see README.md in this directory):
#   * whale_obfpass  - LLVM pass plugin (instruction substitution +
#                      bogus control flow), built when matching LLVM C++
#                      dev headers are available; skipped with a warning
#                      otherwise.
#   * whale_obfuscate- INTERFACE target: link it to a target to apply the
#                      pass plugin to that target's compilation.
#   * whale_pack_upx()- CMake function: UPX-pack a finished executable.
#
# The release-hardening flags themselves live in the root CMakeLists
# (WHALE_HARDEN_RELEASE), scoped to the Release configuration.

# --- LLVM pass plugin -------------------------------------------------------
set(_whale_obfpass_available OFF)

if(NOT MSVC)
    # Hint the LLVM that ships with the active clang (../lib/cmake/llvm
    # relative to the compiler binary), then the usual search paths.
    get_filename_component(_whale_clang_bindir "${CMAKE_CXX_COMPILER}" DIRECTORY)
    get_filename_component(_whale_clang_root "${_whale_clang_bindir}" DIRECTORY)
    find_package(LLVM CONFIG QUIET
        HINTS
            "${_whale_clang_root}/lib/cmake/llvm"
            "C:/Program Files/LLVM/lib/cmake/llvm")

    if(LLVM_FOUND AND EXISTS "${LLVM_INCLUDE_DIRS}/llvm/Passes/PassBuilder.h")
        # Windows caveat: a pass plugin must share ONE LLVM copy with the
        # host clang. The official Windows LLVM tarballs statically link
        # LLVM into clang.exe and ship static component archives, so a
        # plugin linked against them carries a second LLVM copy and
        # crashes inside the host's AnalysisManager. Only build the
        # plugin on Windows when a unified shared-LLVM import library
        # (from an LLVM_BUILD_LLVM_DYLIB build) is present.
        if(WIN32 AND NOT EXISTS "${LLVM_LIBRARY_DIR}/LLVM.lib"
           AND NOT EXISTS "${LLVM_LIBRARY_DIR}/libLLVM.lib")
            set(_whale_obf_warned TRUE)
            message(WARNING
                "WHALE_ENABLE_OBFUSCATION: no shared LLVM import library "
                "(LLVM.lib/libLLVM.lib) found - the pass plugin is skipped "
                "on Windows (release hardening still applies). Build LLVM "
                "with LLVM_BUILD_LLVM_DYLIB=ON to enable the plugin here.")
        else()
        llvm_map_components_to_libnames(_whale_obf_llvm_libs
            support passes core analysis)
        add_library(whale_obfpass MODULE ObfuscatorPass.cpp)
        target_include_directories(whale_obfpass PRIVATE ${LLVM_INCLUDE_DIRS})
        target_compile_definitions(whale_obfpass PRIVATE ${LLVM_DEFINITIONS})
        target_link_libraries(whale_obfpass PRIVATE ${_whale_obf_llvm_libs})
        set_target_properties(whale_obfpass PROPERTIES CXX_STANDARD 17)
        set(_whale_obfpass_available ON)
        message(STATUS "whale_obfpass: building LLVM obfuscation plugin (LLVM ${LLVM_PACKAGE_VERSION})")
        endif()
    endif()
endif()

if(NOT _whale_obfpass_available AND NOT _whale_obf_warned)
    message(WARNING
        "WHALE_ENABLE_OBFUSCATION: LLVM C++ headers were not found, so the "
        "obfuscation pass plugin is skipped (release hardening flags still "
        "apply). Install the LLVM development package matching your clang "
        "major version to enable the SUB/BCF passes.")
endif()

# INTERFACE target a fork links to opt a target into the pass plugin.
add_library(whale_obfuscate INTERFACE)
if(_whale_obfpass_available)
    target_compile_options(whale_obfuscate INTERFACE
        "-fpass-plugin=$<TARGET_FILE:whale_obfpass>")
endif()

# --- UPX packing helper ------------------------------------------------------
# whale_pack_upx(<target>): UPX-pack the finished executable after linking.
# No-op (with the function still defined) unless WHALE_PACK_UPX is on and
# an `upx` binary is on PATH, so call sites can guard with
# `if(COMMAND whale_pack_upx)` or call unconditionally under the subsystem.
function(whale_pack_upx target)
    if(WHALE_PACK_UPX)
        find_program(WHALE_UPX_EXECUTABLE upx)
        if(WHALE_UPX_EXECUTABLE)
            add_custom_command(TARGET ${target} POST_BUILD
                COMMAND ${WHALE_UPX_EXECUTABLE} --best --lzma $<TARGET_FILE:${target}>
                COMMENT "Packing ${target} with UPX"
                VERBATIM)
        endif()
    endif()
endfunction()

if(WHALE_PACK_UPX)
    find_program(WHALE_UPX_EXECUTABLE upx)
    if(NOT WHALE_UPX_EXECUTABLE)
        message(WARNING "WHALE_PACK_UPX=ON but upx was not found on PATH; packing skipped")
    endif()
endif()
