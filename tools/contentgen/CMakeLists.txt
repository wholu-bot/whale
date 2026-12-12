add_executable(whale_contentgen_check reader_check.cpp)
# The Mosaic partition/lod readers now live in whale_scene (the whale_mosaic
# target was folded into it), so carry both the asset and scene include roots.
target_link_libraries(whale_contentgen_check PRIVATE whale_asset whale_scene)

if(MSVC)
    target_compile_options(whale_contentgen_check PRIVATE /W4 /permissive- /Zc:__cplusplus /utf-8)
else()
    target_compile_options(whale_contentgen_check PRIVATE -Wall -Wextra -Wpedantic -Werror)
endif()

# Magic wrapper: UPX-pack when WHALE_PACK_UPX is on and upx exists.
if(COMMAND whale_pack_upx)
    whale_pack_upx(whale_contentgen_check)
endif()
