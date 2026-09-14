# homework_07/CMakeLists.txt
# This is a subproject of the course's root CMakeLists.txt
# - CXX standard, extensions, NDEBUG, warning flags etc.
#   should be defined in the root CMakeLists.txt or in CMakePresets.json.
# - Here we only declare the libary and the executable

# --- core library (shared between executable and tests) ----------

add_library(drone_core STATIC
   src/AnalyticalSolver.cpp
   src/Factory.cpp
   src/JsonConfigLoader.cpp
   src/JsonTargetProvider.cpp
   src/MissionProcessor.cpp  
)
target_include_directories(drone_core PUBLIC include)
target_compile_options(drone_core PRIVATE -Wall -Wextra -pedantic)
target_compile_definitions(drone_core PUBLIC
   $<$<CONFIG:Debug>:ENABLE_DEBUG=1>
)

# --- executable --------------------------------------------------
add_executable(drone_simulator src/main.cpp)
target_link_libraries(drone_simulator PRIVATE drone_core)
target_compile_options(drone_simulator PRIVATE -Wall -Wextra -pedantic)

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
add_custom_target(copy_data ALL
   DEPENDS ${CMAKE_CURRENT_BINARY_DIR}/ammo.json
           ${CMAKE_CURRENT_BINARY_DIR}/config.json
           ${CMAKE_CURRENT_BINARY_DIR}/targets.json
)

add_dependencies(drone_simulator copy_data)
# --- tests (TO DO: implement later) ----------------------------
# add_executable(test_solver test/test_solver.cpp)
# target_link_libraries(test_solver PRIVATE drone_core)