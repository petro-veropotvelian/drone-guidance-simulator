cmake_minimum_required(VERSION 3.20)

# Umbrella CMake project tying together the evolution of a C++20 drone
# mission simulator / autopilot, from its first modular architecture
# through multithreading, real-hardware UART/GPIO control, MAVLink
# telemetry, and finally the course project comparing two guidance
# algorithms. Each stage lives in its own homework_XX directory and is
# added below in the order it was built; see the root README.md for the
# story and Course_Project/README.md for the research write-up.
project(drone_guidance_simulator LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# clangd reads compile_commands.json and thereby sees the same include
# paths, defines, and flags as the real CMake build.
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(BUILD_TESTING "Enable testing" ${PROJECT_IS_TOP_LEVEL})
if(BUILD_TESTING)
   enable_testing()
endif()

#-------------------------------------------------------------------------
# Common compile options for every target in the project.
# Generator expressions ($<$<CONFIG:...>:...>) pick flags by build type.
#-------------------------------------------------------------------------
add_compile_options(
   -Wall -Wextra -Wpedantic -Wshadow -Wconversion

   $<$<CONFIG:Debug>:-O0>
   $<$<CONFIG:Debug>:-g3>
   $<$<CONFIG:Debug>:-fno-omit-frame-pointer>
   $<$<CONFIG:Debug>:-fsanitize=address,undefined>

   $<$<CONFIG:RelWithDebInfo>:-O2>
   $<$<CONFIG:RelWithDebInfo>:-g>
   $<$<CONFIG:RelWithDebInfo>:-DNDEBUG>

   $<$<CONFIG:Release>:-O3>
   $<$<CONFIG:Release>:-DNDEBUG>
)

add_link_options(
   $<$<CONFIG:Debug>:-fsanitize=address,undefined>
)

# --- Stage by stage -------------------------------------------------
# Homework 7: first pass at interfaces, patterns, and layered classes
add_subdirectory(homework_07)
# Homework 8: project structure and STL containers
add_subdirectory(homework_08)
# Homework 9: smart pointers, states, and a table-driven ballistic solver
add_subdirectory(homework_09)
# Homework 10: multithreading — targets, physics, and mission processing
#              in separate threads
add_subdirectory(homework_10)
# Homework 11: real-hardware control of a drone over UART + GPIO, with
#              automatic ammunition drop (Raspberry Pi)
add_subdirectory(homework_11)
# Homework 15: posting simulator results to the course server over HTTP,
#              with retry logic
add_subdirectory(homework_15)
# Homework 17: drone telemetry over MAVLink/UDP, viewable in QGroundControl
add_subdirectory(homework_17)
# Course project: research comparing a baseline and an enhanced
#                 guidance/pursuit algorithm across 150 automated runs
add_subdirectory(Course_Project)
