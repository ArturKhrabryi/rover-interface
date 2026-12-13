cmake_minimum_required(VERSION 3.24)
project(mars_surface LANGUAGES C CXX)

find_package(Vulkan REQUIRED COMPONENTS glslangValidator)
find_package(Threads REQUIRED)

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

add_executable(mars src/main.cpp src/terrain.cpp src/terrain_lod.cpp src/renderer.cpp src/hud.cpp src/surface_material.cpp src/rover.cpp src/console.cpp
    src/rover_physics.cpp src/rover_model.cpp src/settings.cpp ${shader_headers})
target_compile_features(mars PRIVATE cxx_std_20)
set_target_properties(mars PROPERTIES CXX_EXTENSIONS OFF)
target_include_directories(mars PRIVATE "${CMAKE_CURRENT_BINARY_DIR}")
target_link_libraries(mars PRIVATE Vulkan::Vulkan glfw glm::glm Threads::Threads)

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
