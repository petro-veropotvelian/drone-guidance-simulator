# homework_11/CMakeLists.txt
# This is a subproject of the course's root CMakeLists.txt
# - CXX standard, extensions, NDEBUG, warning flags etc.
#   should be defined in the root CMakeLists.txt or in CMakePresets.json.
# - Here we only declare the libary and the executable

# --- core library (shared between executable and tests) ----------
find_package(Threads REQUIRED)
add_library(drone_core15 STATIC
   src/Autopilot.cpp
   src/AnalyticalSolver.cpp
   src/BallisticTable.cpp
   src/DropGeometry.cpp
   src/Guidance.cpp
   src/TableSolver.cpp
)
target_include_directories(drone_core15 PUBLIC include)
target_compile_options(drone_core15 PRIVATE -Wall -Wextra -pedantic)
target_compile_definitions(drone_core15 PUBLIC
   $<$<CONFIG:Debug>:ENABLE_DEBUG=1>
   $<$<NOT:$<CONFIG:Debug>>:ENABLE_DEBUG=0>
)

target_link_libraries(drone_core15 PUBLIC Threads::Threads)

# --- data (ballistic_table.txt -- used by CTableSolver) -----------
add_custom_command(
   OUTPUT  ${CMAKE_CURRENT_BINARY_DIR}/ballistic_table.txt
   COMMAND ${CMAKE_COMMAND} -E copy
           ${CMAKE_CURRENT_SOURCE_DIR}/data/ballistic_table.txt
           ${CMAKE_CURRENT_BINARY_DIR}/ballistic_table.txt
   DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/data/ballistic_table.txt
)
add_custom_target(copy_data15 ALL
   DEPENDS ${CMAKE_CURRENT_BINARY_DIR}/ballistic_table.txt
)

# --- Homework_15: autopilot via UART + GPIO ------------------------
# Links the shared business logic (drone_core11 -- ballistic solvers,
# DropGeometry, Guidance) but instead of local physics and a local
# target provider it communicates with an external checker over UART
# (drone_link.h) and controls the START/DROP lines via libgpiod.

add_executable(result_reporter src/result_reporter.cpp)
target_include_directories(result_reporter PRIVATE src)
target_compile_options(result_reporter PRIVATE -Wall -Wextra -pedantic)

find_package(Threads REQUIRED)
target_link_libraries(result_reporter PRIVATE Threads::Threads)

find_library(GPIOD_LIB gpiod)
if(NOT GPIOD_LIB)
   message(WARNING "libgpiod not found -- drone_autopilot11 will not be built. "
                    "Install with: sudo apt install libgpiod-dev")
else()
   add_executable(drone_autopilot15
      src/UartLink.cpp
      src/GpioLine.cpp
      src/main.cpp
   )
   target_link_libraries(drone_autopilot15 PRIVATE drone_core15 ${GPIOD_LIB})
   target_compile_options(drone_autopilot15 PRIVATE -Wall -Wextra -pedantic)
   add_dependencies(drone_autopilot15 copy_data15)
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

   add_executable(drone_tests15
      tests/autopilot_tests.cpp
      tests/solver_tests.cpp
   )
   target_link_libraries(drone_tests15 PRIVATE drone_core15 GTest::gtest_main)

   include(GoogleTest)
   gtest_discover_tests(drone_tests15 DISCOVERY_MODE PRE_TEST)
endif()