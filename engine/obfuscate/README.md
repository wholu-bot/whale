# Whale obfuscation subsystem (optional, for downstream forks)

This directory is an **opt-in add-on**, not part of the stock build.
The stock project builds and ships without it: every switch below
defaults to OFF. If you fork Whale to ship your own engine build, you
can turn this subsystem on to make casual reverse engineering of your
binaries slower and less rewarding.

## What it provides

| Layer | Switch | Effect |
|---|---|---|
| Release hardening | `WHALE_HARDEN_RELEASE=ON` | Strip symbols, garbage-collect unreferenced sections, ICF-fold identical code, hidden visibility, scrub build paths and compiler ident comments, stack-protector hardening, forced LTO. Release configuration only. |
| UPX packing | `WHALE_PACK_UPX=ON` + `whale_pack_upx(<target>)` | Compress finished executables with UPX (`--best --lzma`) after linking. Requires `upx` on PATH. |
| LLVM pass plugin | `WHALE_ENABLE_OBFUSCATION=ON` | Builds `whale_obfpass` (MBA instruction substitution + bogus control flow). Link the `whale_obfuscate` INTERFACE target to a target to apply it. |
| Data packer | `tools/rs/packer` (`whale_packer`) | RLE + XOR-keystream wrapping for data/asset payloads. Independent host tool; see its crate docs. |
| String encryption | `whale/core/Obfuscate.h` | `WHALE_XOR_STRING("...")` compile-time XOR strings and `whale::obf` MBA arithmetic helpers for sensitive literals/arithmetic. Source-level, opt-in per use site. |

## Enabling it in your fork

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
    -DWHALE_ENABLE_OBFUSCATION=ON \
    -DWHALE_HARDEN_RELEASE=ON \
    -DWHALE_PACK_UPX=ON
cmake --build build
```

To apply the LLVM passes to one target (recommended: protect only
sensitive targets, not the whole tree):

```cmake
target_link_libraries(my_game PRIVATE whale_obfuscate)
```

## Requirements and honest limits

- The pass plugin needs LLVM C++ development headers/libs matching
  your clang's LLVM major version. If they are not found, configuration
  warns and skips the plugin; the hardening flags and UPX still work.
- On Windows, the plugin additionally needs a *shared* LLVM build
  (`LLVM_BUILD_LLVM_DYLIB=ON`, providing `LLVM.lib`/`libLLVM.lib`):
  the official Windows tarballs statically link LLVM into clang.exe,
  and a plugin linked against those static archives carries a second
  LLVM copy that crashes inside the host. Configuration detects this
  and skips the plugin with a warning instead. Linux/macOS hosts
  resolve plugin symbols from the host process and work as-is.
- The BCF pass deliberately skips functions with exception-handling
  constructs. The SUB pass skips `optnone` functions.
- These layers raise the *cost* of reverse engineering (minutes to
  days for a casual analyst). They do not make it impossible: a
  determined analyst with a debugger and time still wins. There is no
  unbreakable client-side protection; treat this as a deterrent, and
  keep real secrets (keys, entitlements) off the client, on a server.
- UPX-packed binaries are occasionally flagged by antivirus heuristics.
  Test your distribution channel before shipping packed builds.
- Hidden visibility can affect plugin-style shared libraries that rely
  on default-exported symbols. Keep hardening for application builds,
  or export the symbols your plugins need explicitly.
