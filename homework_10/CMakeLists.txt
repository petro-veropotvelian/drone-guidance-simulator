# homework_10/CMakeLists.txt
# This is a subproject of the course's root CMakeLists.txt
# - CXX standard, extensions, NDEBUG, warning flags etc.
#   should be defined in the root CMakeLists.txt or in CMakePresets.json.
# - Here we only declare the libary and the executable

# --- core library (shared between executable and tests) ----------
find_package(Threads REQUIRED)
add_library(drone_core10 STATIC
   src/AnalyticalSolver.cpp
   src/BallisticTable.cpp
   src/DronePhysics.cpp
   src/DropGeometry.cpp
   src/Guidance.cpp
   src/Factory.cpp
   src/JsonConfigLoader.cpp
   src/JsonTargetProvider.cpp
   src/MissionJsonWriter.cpp
   src/MissionProcessor.cpp
   src/StateAccelerating.cpp
   src/StateDecelerating.cpp
   src/StateMoving.cpp
   src/StateStopped.cpp
   src/StateTurning.cpp
   src/TableSolver.cpp 
   src/ThreadSafeTargetProvider.cpp
)
target_include_directories(drone_core10 PUBLIC include)
target_compile_options(drone_core10 PRIVATE -Wall -Wextra -pedantic)
target_compile_definitions(drone_core10 PUBLIC
   $<$<CONFIG:Debug>:ENABLE_DEBUG=1>
   $<$<NOT:$<CONFIG:Debug>>:ENABLE_DEBUG=0>
)

# --- executable --------------------------------------------------
add_executable(drone_simulator10 src/main.cpp)
target_link_libraries(drone_core10 PUBLIC Threads::Threads)
target_link_libraries(drone_simulator10 PRIVATE drone_core10)
target_compile_options(drone_simulator10 PRIVATE -Wall -Wextra -pedantic)

# --- data (to check)----------------------------------------------
add_custom_command(
   OUTPUT  ${CMAKE_CURRENT_BINARY_DIR}/ammo.json
   COMMAND ${CMAKE_COMMAND} -E copy
           ${CMAKE_CURRENT_SOURCE_DIR}/data/ammo.json
           ${CMAKE_CURRENT_BINARY_DIR}/ammo.json
   DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/data/ammo.json
)
add_custom_command(
   OUTPUT  ${CMAKE_CURRENT_BINARY_DIR}/config.json
   COMMAND ${CMAKE_COMMAND} -E copy
           ${CMAKE_CURRENT_SOURCE_DIR}/data/config.json
           ${CMAKE_CURRENT_BINARY_DIR}/config.json
   DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/data/config.json
)
add_custom_command(
   OUTPUT  ${CMAKE_CURRENT_BINARY_DIR}/targets.json
   COMMAND ${CMAKE_COMMAND} -E copy
           ${CMAKE_CURRENT_SOURCE_DIR}/data/targets.json
           ${CMAKE_CURRENT_BINARY_DIR}/targets.json
   DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/data/targets.json
)
add_custom_command(
   OUTPUT  ${CMAKE_CURRENT_BINARY_DIR}/ballistic_table.txt
   COMMAND ${CMAKE_COMMAND} -E copy
           ${CMAKE_CURRENT_SOURCE_DIR}/data/ballistic_table.txt
           ${CMAKE_CURRENT_BINARY_DIR}/ballistic_table.txt
   DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/data/ballistic_table.txt
)
add_custom_target(copy_data10 ALL
   DEPENDS ${CMAKE_CURRENT_BINARY_DIR}/ammo.json
           ${CMAKE_CURRENT_BINARY_DIR}/config.json
           ${CMAKE_CURRENT_BINARY_DIR}/targets.json
           ${CMAKE_CURRENT_BINARY_DIR}/ballistic_table.txt
)

add_dependencies(drone_simulator10 copy_data10)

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
   # Keep GTest from clobbering parent build settings on Windows.
   set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
   FetchContent_MakeAvailable(googletest)

   add_executable(drone_tests10
      tests/solver_tests.cpp
      tests/loader_tests.cpp
      tests/mission_tests.cpp
      tests/physics_tests.cpp
      tests/queue_tests.cpp
      tests/provider_tests.cpp
   )
   # Tests must NOT inherit the project-wide sanitizer flags blindly if the
   # root already adds them; here we only link against the core library and
   # GTest. Sanitizers from the Debug preset still apply and are desirable.
   target_link_libraries(drone_tests10 PRIVATE drone_core10 GTest::gtest_main)

   include(GoogleTest)
   gtest_discover_tests(drone_tests10 DISCOVERY_MODE PRE_TEST)
endif()
