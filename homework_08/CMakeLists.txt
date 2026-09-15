# homework_08/CMakeLists.txt
# This is a subproject of the course's root CMakeLists.txt
# - CXX standard, extensions, NDEBUG, warning flags etc.
#   should be defined in the root CMakeLists.txt or in CMakePresets.json.
# - Here we only declare the libary and the executable

# --- core library (shared between executable and tests) ----------

add_library(drone_core8 STATIC
   src/AnalyticalSolver.cpp
   src/Factory.cpp
   src/JsonConfigLoader.cpp
   src/JsonTargetProvider.cpp
   src/MissionProcessor.cpp  
)
target_include_directories(drone_core8 PUBLIC include)
target_compile_options(drone_core8 PRIVATE -Wall -Wextra -pedantic)
target_compile_definitions(drone_core8 PUBLIC
   $<$<CONFIG:Debug>:ENABLE_DEBUG=1>
   $<$<NOT:$<CONFIG:Debug>>:ENABLE_DEBUG=0>
)

# --- executable --------------------------------------------------
add_executable(drone_simulator8 src/main.cpp)
target_link_libraries(drone_simulator8 PRIVATE drone_core8)
target_compile_options(drone_simulator8 PRIVATE -Wall -Wextra -pedantic)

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
add_custom_target(copy_data8 ALL
   DEPENDS ${CMAKE_CURRENT_BINARY_DIR}/ammo.json
           ${CMAKE_CURRENT_BINARY_DIR}/config.json
           ${CMAKE_CURRENT_BINARY_DIR}/targets.json
)

add_dependencies(drone_simulator8 copy_data8)

# --- tests (only with BUILD_TESTING and not cross-compiling) -----
# Run native tests:  cmake --preset debug -DBUILD_TESTING=ON
#                    cmake --build  --preset debug
#                    ctest --preset debug   (or: ctest --test-dir build/debug)
if(BUILD_TESTING AND NOT CMAKE_CROSSCOMPILING)
   include(FetchContent)
   FetchContent_Declare(
      googletest
      GIT_REPOSITORY https://github.com/google/googletest.git
      GIT_TAG        v1.14.0
   )
   # Keep GTest from clobbering parent build settings on Windows.
   set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
   FetchContent_MakeAvailable(googletest)

   add_executable(drone_tests8
      tests/solver_tests.cpp
      tests/loader_tests.cpp
      tests/mission_tests.cpp
   )
   # Tests must NOT inherit the project-wide sanitizer flags blindly if the
   # root already adds them; here we only link against the core library and
   # GTest. Sanitizers from the Debug preset still apply and are desirable.
   target_link_libraries(drone_tests8 PRIVATE drone_core8 GTest::gtest_main)

   include(GoogleTest)
   gtest_discover_tests(drone_tests8 DISCOVERY_MODE PRE_TEST)
endif()
