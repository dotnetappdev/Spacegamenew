cmake_minimum_required(VERSION 3.16)
project(OrbitalOps LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

# GLFW: use the system package if present, otherwise fetch it.
find_package(glfw3 3.3 QUIET)
if(NOT glfw3_FOUND)
  include(FetchContent)
  set(GLFW_BUILD_DOCS OFF CACHE BOOL "" FORCE)
  set(GLFW_BUILD_TESTS OFF CACHE BOOL "" FORCE)
  set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
  FetchContent_Declare(glfw GIT_REPOSITORY https://github.com/glfw/glfw.git GIT_TAG 3.4)
  FetchContent_MakeAvailable(glfw)
endif()
find_package(OpenGL REQUIRED)

set(TP ${CMAKE_CURRENT_SOURCE_DIR}/third_party)
add_library(thirdparty STATIC
  ${TP}/glad/src/gl.c
  ${TP}/imgui/imgui.cpp ${TP}/imgui/imgui_draw.cpp ${TP}/imgui/imgui_tables.cpp ${TP}/imgui/imgui_widgets.cpp
  ${TP}/imgui/backends/imgui_impl_glfw.cpp ${TP}/imgui/backends/imgui_impl_opengl3.cpp)
target_include_directories(thirdparty PUBLIC ${TP}/glad/include ${TP}/imgui ${TP}/imgui/backends ${TP}/stb ${TP}/cgltf)
target_link_libraries(thirdparty PUBLIC glfw OpenGL::GL)

file(GLOB SIM_SRC src/sim/*.cpp)
add_library(orbsim STATIC ${SIM_SRC})

file(GLOB GAME_SRC src/engine/*.cpp src/game/*.cpp)
add_executable(OrbitalOps src/main.cpp ${GAME_SRC})
target_link_libraries(OrbitalOps PRIVATE orbsim thirdparty)
target_compile_definitions(OrbitalOps PRIVATE ORBITAL_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
if(MSVC)
  target_compile_options(OrbitalOps PRIVATE /W3 /utf-8)
  target_compile_definitions(OrbitalOps PRIVATE _CRT_SECURE_NO_WARNINGS NOMINMAX)
  set_property(DIRECTORY PROPERTY VS_STARTUP_PROJECT OrbitalOps)
else()
  target_compile_options(OrbitalOps PRIVATE -Wall -Wextra)
endif()

# Headless mission regression tests (no graphics)
add_executable(simtest tools/simtest.cpp)
target_link_libraries(simtest PRIVATE orbsim)
