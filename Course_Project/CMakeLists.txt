# Course_Project/CMakeLists.txt
# This is a subproject of the course's root CMakeLists.txt
# - CXX standard, extensions, NDEBUG, warning flags etc.
#   should be defined in the root CMakeLists.txt or in CMakePresets.json.
# - Here we only declare the libary and the executable

# --- core library (shared between executable and tests) ----------
find_package(Threads REQUIRED)
add_library(drone_coreCP STATIC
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
   src/StateApproachCruise.cpp
   src/StateDecelerating.cpp
   src/StateMatchSpeed.cpp
   src/StateMoving.cpp
   src/StateStopped.cpp
   src/StateTurning.cpp
   src/TableSolver.cpp
)
target_include_directories(drone_coreCP PUBLIC include)
target_compile_options(drone_coreCP PRIVATE -Wall -Wextra -pedantic)
target_compile_definitions(drone_coreCP PUBLIC
   $<$<CONFIG:Debug>:ENABLE_DEBUG=1>
   $<$<NOT:$<CONFIG:Debug>>:ENABLE_DEBUG=0>
)

# --- executable --------------------------------------------------
add_executable(drone_simulatorCP src/main.cpp)
target_link_libraries(drone_coreCP PUBLIC Threads::Threads)
target_link_libraries(drone_simulatorCP PRIVATE drone_coreCP)
target_compile_options(drone_simulatorCP PRIVATE -Wall -Wextra -pedantic)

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
add_custom_target(copy_dataCP ALL
   DEPENDS ${CMAKE_CURRENT_BINARY_DIR}/ammo.json
           ${CMAKE_CURRENT_BINARY_DIR}/config.json
           ${CMAKE_CURRENT_BINARY_DIR}/targets.json
           ${CMAKE_CURRENT_BINARY_DIR}/ballistic_table.txt
)

add_dependencies(drone_simulatorCP copy_dataCP)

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

   add_executable(drone_testsCP
      tests/guidance_tests.cpp
      tests/solver_tests.cpp
      tests/loader_tests.cpp
      tests/mission_tests.cpp
      tests/physics_tests.cpp
   )
   # Tests must NOT inherit the project-wide sanitizer flags blindly if the
   # root already adds them; here we only link against the core library and
   # GTest. Sanitizers from the Debug preset still apply and are desirable.
   target_link_libraries(drone_testsCP PRIVATE drone_coreCP GTest::gtest_main)

   include(GoogleTest)
   gtest_discover_tests(drone_testsCP DISCOVERY_MODE PRE_TEST)
endif()
