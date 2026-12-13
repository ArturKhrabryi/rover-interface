cmake_minimum_required(VERSION 3.24)
project(mars_surface LANGUAGES C CXX)

find_package(Vulkan REQUIRED COMPONENTS glslangValidator)
find_package(Threads REQUIRED)
find_package(Freetype REQUIRED)

include(FetchContent)
set(GLFW_BUILD_DOCS OFF CACHE BOOL "Build GLFW documentation")
set(GLFW_INSTALL OFF CACHE BOOL "Install GLFW")
set(GLM_BUILD_LIBRARY OFF CACHE BOOL "Build GLM as a compiled library")

FetchContent_Declare(glfw3
    URL https://github.com/glfw/glfw/releases/download/3.4/glfw-3.4.zip
    URL_HASH SHA256=b5ec004b2712fd08e8861dc271428f048775200a2df719ccf575143ba749a3e9
    TLS_VERIFY TRUE
    FIND_PACKAGE_ARGS 3.3 CONFIG
)
FetchContent_Declare(glm
    URL https://github.com/g-truc/glm/archive/1.0.1.tar.gz
    URL_HASH SHA512=c6c6fa1ea7a7e97820e36ee042a78be248ae828c99c1b1111080d9bf334a5160c9993a70312351c92a867cd49907c95f9f357c8dfe2bc29946da6e83e27ba20c
    TLS_VERIFY TRUE
    FIND_PACKAGE_ARGS CONFIG
)
FetchContent_MakeAvailable(glfw3 glm)

set(shader_headers)
foreach(material IN ITEMS terrain rover hud)
    foreach(stage IN ITEMS vert frag)
        set(source "${CMAKE_CURRENT_SOURCE_DIR}/shaders/${material}.${stage}")
        set(header "${CMAKE_CURRENT_BINARY_DIR}/${material}_${stage}.hpp")
        add_custom_command(
            OUTPUT "${header}"
            COMMAND Vulkan::glslangValidator -V --vn ${material}_${stage}_spirv -o "${header}" "${source}"
            DEPENDS "${source}"
            VERBATIM
        )
        list(APPEND shader_headers "${header}")
    endforeach()
endforeach()

set(CMAKE_CXX_EXTENSIONS OFF)

add_library(mars_config_core STATIC src/settings.cpp src/launch_settings.cpp)
target_compile_features(mars_config_core PUBLIC cxx_std_20)
target_include_directories(mars_config_core PUBLIC src)
target_link_libraries(mars_config_core PRIVATE glm::glm)

add_library(mars_core STATIC
    src/terrain.cpp src/rover.cpp src/rover_physics.cpp src/rover_model.cpp
    src/console.cpp src/hud.cpp src/launcher_font.cpp)
target_link_libraries(mars_core PUBLIC mars_config_core glm::glm PRIVATE Threads::Threads Freetype::Freetype)

option(MARS_ENABLE_PCH "Precompile standard library and GLM headers for mars_core" OFF)
if(MARS_ENABLE_PCH)
    target_precompile_headers(mars_core PRIVATE
        <algorithm> <array> <cmath> <cstdint> <memory> <optional> <span> <string> <string_view> <vector>
        <glm/vec2.hpp> <glm/vec3.hpp> <glm/vec4.hpp> <glm/mat4x4.hpp>)
endif()

add_executable(mars src/main.cpp src/launcher.cpp src/terrain_lod.cpp src/renderer.cpp
    src/surface_material.cpp src/shaders.cpp ${shader_headers})
target_include_directories(mars PRIVATE "${CMAKE_CURRENT_BINARY_DIR}")
target_link_libraries(mars PRIVATE mars_core Vulkan::Vulkan glfw Threads::Threads)

if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    get_target_property(glfw_imported glfw IMPORTED)
    if(glfw_imported)
        include(CheckLibraryExists)
        check_library_exists(glfw glfwGetX11Monitor "" MARS_GLFW_HAS_X11)
    else()
        set(MARS_GLFW_HAS_X11 ${GLFW_BUILD_X11})
    endif()
    if(MARS_GLFW_HAS_X11)
        find_package(X11 REQUIRED COMPONENTS Xrandr)
        target_sources(mars PRIVATE src/x11_refresh.cpp)
        target_compile_definitions(mars PRIVATE MARS_X11)
        target_link_libraries(mars PRIVATE X11::Xrandr)
    endif()
endif()

set(mars_symlink_default OFF)
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    set(mars_symlink_default ON)
endif()
option(MARS_SYMLINK_ASSETS "Link runtime assets to the source tree instead of copying them" ${mars_symlink_default})

function(mars_asset target name)
    set(source "${CMAKE_CURRENT_SOURCE_DIR}/assets/${name}")
    if(ARGN)
        set(inputs ${ARGN})
        list(TRANSFORM inputs PREPEND "${source}/")
    else()
        set(inputs "${source}")
    endif()
    add_custom_target(${target}
        COMMAND "${CMAKE_COMMAND}" "-DINPUT=${source}" "-DOUTPUT_DIR=$<TARGET_FILE_DIR:mars>"
                "-DFILES=${ARGN}" "-DSYMLINK=${MARS_SYMLINK_ASSETS}"
                -P "${CMAKE_CURRENT_SOURCE_DIR}/cmake/stage_asset.cmake"
        DEPENDS ${inputs}
        VERBATIM
    )
endfunction()

mars_asset(mars_rover_asset rover-mesh.bin)
mars_asset(mars_surface_asset mars-regolith.ppm)
# JetBrains Mono Regular from https://github.com/JetBrains/JetBrainsMono/tree/v2.304
mars_asset(mars_launcher_font fonts JetBrainsMono-Regular.ttf OFL.txt)

set(mars_ini "${CMAKE_CURRENT_SOURCE_DIR}/mars.ini")
set(copy_default_ini "${CMAKE_CURRENT_SOURCE_DIR}/cmake/copy_default_ini.cmake")
add_custom_target(mars_config
    COMMAND "${CMAKE_COMMAND}" -E make_directory "$<TARGET_FILE_DIR:mars>"
    COMMAND "${CMAKE_COMMAND}" "-DINPUT=${mars_ini}" "-DOUTPUT=$<TARGET_FILE_DIR:mars>/mars.ini" -P "${copy_default_ini}"
    DEPENDS "${mars_ini}" "${copy_default_ini}"
    VERBATIM
)
add_dependencies(mars mars_rover_asset mars_surface_asset mars_launcher_font mars_config)

option(BUILD_TESTING "Build tests" OFF)
include(CTest)
if(BUILD_TESTING)
    add_executable(launch_tests tests/launch_settings.cpp)
    target_link_libraries(launch_tests PRIVATE mars_config_core)
    add_test(NAME launch_settings COMMAND launch_tests "${CMAKE_CURRENT_BINARY_DIR}/launch-test" "${mars_ini}")

    add_executable(terminal_tests tests/terminal.cpp)
    target_link_libraries(terminal_tests PRIVATE mars_core)
    add_dependencies(terminal_tests mars_rover_asset mars_launcher_font)
    add_test(NAME terminal COMMAND terminal_tests "${mars_ini}")
endif()
