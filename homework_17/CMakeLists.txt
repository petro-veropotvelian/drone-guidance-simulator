# homework_17/CMakeLists.txt
# This is a subproject of the course's root CMakeLists.txt
# - CXX standard, extensions, NDEBUG, warning flags etc.
#   should be defined in the root CMakeLists.txt or in CMakePresets.json.
# - Here we only declare the libary and the executable
# --- core library (shared between executable and tests) ----------
cmake_minimum_required(VERSION 3.20)
find_package(Threads REQUIRED)
add_library(drone_core17 STATIC
   src/Autopilot.cpp
   src/AnalyticalSolver.cpp
   src/BallisticTable.cpp
   src/DropAckTracker.cpp
   src/DropGeometry.cpp
   src/GeoRef.cpp
   src/Guidance.cpp
   src/TableSolver.cpp
)

target_include_directories(drone_core17 PUBLIC include)
target_compile_options(drone_core17 PRIVATE -Wall -Wextra -pedantic)
target_compile_definitions(drone_core17 PUBLIC
   $<$<CONFIG:Debug>:ENABLE_DEBUG=1>
   $<$<NOT:$<CONFIG:Debug>>:ENABLE_DEBUG=0>
)

target_link_libraries(drone_core17 PUBLIC Threads::Threads)

# --- data (ballistic_table.txt -- used by CTableSolver) -----------
add_custom_command(
   OUTPUT  ${CMAKE_CURRENT_BINARY_DIR}/ballistic_table.txt
   COMMAND ${CMAKE_COMMAND} -E copy
           ${CMAKE_CURRENT_SOURCE_DIR}/data/ballistic_table.txt
           ${CMAKE_CURRENT_BINARY_DIR}/ballistic_table.txt
   DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/data/ballistic_table.txt
)
add_custom_target(copy_data17 ALL
   DEPENDS ${CMAKE_CURRENT_BINARY_DIR}/ballistic_table.txt
)
# --- MAVLink (header-only, mavlink/c_library_v2) -------------------
include(FetchContent)
FetchContent_Declare(
   mavlink_c_lib
   GIT_REPOSITORY https://github.com/mavlink/c_library_v2.git
   GIT_TAG 16b24a5e8900ffbc3f378e6d3b3d9de4f9cfccfd # the last commit as of 19.08.2026
)
FetchContent_MakeAvailable(mavlink_c_lib)

# --- Homework_17: Drone telemetry over MAVLink/UDP -----------------
# Links the shared business logic (drone_core17 -- ballistic solvers,
# DropGeometry, Guidance) but instead of local physics and a local
# target provider it communicates with an external checker over UART
# (drone_link.h) and controls the START/DROP lines via libgpiod.
find_library(GPIOD_LIB gpiod)
if(NOT GPIOD_LIB)
   message(WARNING "libgpiod not found -- drone_autopilot17 will not be built. "
                    "Install with: sudo apt install libgpiod-dev")
else()
   add_executable(drone_autopilot17
      src/UartLink.cpp
      src/GpioLine.cpp
      src/MavlinkUdpLink.cpp
      src/main.cpp
   )
   target_link_libraries(drone_autopilot17 PRIVATE drone_core17 ${GPIOD_LIB})
   target_include_directories(drone_autopilot17 SYSTEM PRIVATE ${mavlink_c_lib_SOURCE_DIR})
   target_compile_options(drone_autopilot17 PRIVATE -Wall -Wextra -pedantic)
   add_dependencies(drone_autopilot17 copy_data17)
endif()

# --- tests (only with BUILD_TESTING and not cross-compiling) -----
# Run native tests:  cmake --preset debug -DBUILD_TESTING=ON
#                    cmake --build  --preset debug
#                    ctest --preset debug   (or: ctest --test-dir build/debug)
if(BUILD_TESTING AND NOT CMAKE_CROSSCOMPILING)
   find_package(Threads REQUIRED)
   include(FetchContent)
   FetchContent_Declare(
      googletest
      GIT_REPOSITORY https://github.com/google/googletest.git
      GIT_TAG        v1.14.0
   )
   set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
   FetchContent_MakeAvailable(googletest)

   add_executable(drone_tests17
      tests/autopilot_tests.cpp
      tests/droptracker_tests.cpp
      tests/georef_tests.cpp
      tests/solver_tests.cpp
   )
   target_link_libraries(drone_tests17 PRIVATE drone_core17 GTest::gtest_main)

   include(GoogleTest)
   gtest_discover_tests(drone_tests17 DISCOVERY_MODE PRE_TEST)
endif()