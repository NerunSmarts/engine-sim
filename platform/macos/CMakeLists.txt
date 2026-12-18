cmake_policy(SET CMP0079 NEW)

find_library(ENGINE_SIM_APPKIT AppKit REQUIRED)
find_library(ENGINE_SIM_METAL Metal REQUIRED)
find_library(ENGINE_SIM_QUARTZ_CORE QuartzCore REQUIRED)
find_library(ENGINE_SIM_UNIFORM_TYPES UniformTypeIdentifiers REQUIRED)

FetchContent_Declare(
    sse2neon
    URL https://codeload.github.com/DLTcollab/sse2neon/tar.gz/2272251cc3ad9cba8b8c47c4065811cfb396b802
    URL_HASH SHA256=ac1d2bce4d024e30ebc74d7a50b2a5c28534c7ed2f693582833325a05e876a9a
    SOURCE_SUBDIR cmake-unused
)
FetchContent_MakeAvailable(sse2neon)

file(READ "${CMAKE_CURRENT_SOURCE_DIR}/shaders.metal" ENGINE_SIM_METAL_SOURCE)
configure_file(metal_shader_source.h.in metal_shader_source.h @ONLY)

target_sources(delta-core PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/metal_device.mm")
target_include_directories(delta-core
    PRIVATE
        "${CMAKE_CURRENT_BINARY_DIR}"
        "${PROJECT_SOURCE_DIR}/dependencies/submodules/delta-studio/include"
)
target_include_directories(delta-core SYSTEM PUBLIC "${sse2neon_SOURCE_DIR}")
target_include_directories(delta-physics SYSTEM PRIVATE "${sse2neon_SOURCE_DIR}")
target_compile_options(delta-core PRIVATE $<$<COMPILE_LANGUAGE:OBJCXX>:-fobjc-arc>)
target_link_libraries(delta-core PUBLIC
    "${ENGINE_SIM_METAL}"
    "${ENGINE_SIM_QUARTZ_CORE}"
)

target_sources(engine-sim-app PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/file_dialog.mm")
target_compile_options(engine-sim-app PRIVATE $<$<COMPILE_LANGUAGE:OBJCXX>:-fobjc-arc>)
target_link_libraries(engine-sim-app
    "${ENGINE_SIM_APPKIT}"
    "${ENGINE_SIM_UNIFORM_TYPES}"
)
