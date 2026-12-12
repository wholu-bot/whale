add_subdirectory(cine)
add_subdirectory(cooker)
add_subdirectory(contentgen)
add_subdirectory(pak)
add_subdirectory(symbols)
add_subdirectory(scriptvm)
add_subdirectory(hrir_bake)
# Headless scene-editing host for the local automation endpoint.
add_subdirectory(automation)
# Frame-by-frame cinematic exporter (PNG sequence + ffmpeg mux). Its own
# CMakeLists still gates the executable on WHALE_BUILD_GRAPHICS.
add_subdirectory(video)

if(WHALE_BUILD_RUST_TOOLS)
    add_subdirectory(rs/asset-audit)
    add_subdirectory(rs/packer)
endif()
