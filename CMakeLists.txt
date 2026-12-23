cmake_minimum_required(VERSION 3.20)
project(rtk_program VERSION 0.3.0 LANGUAGES CXX)

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_BINARY_DIR)
  message(FATAL_ERROR "Use an out-of-source build directory (see CMakePresets.json).")
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
# Fixed, local source trees. Configuration never downloads dependencies.
set(RTK_THIRD_PARTY "${PROJECT_SOURCE_DIR}/third_party")
set(required_files eigen-3.4.0/Eigen/Core json/single_include/nlohmann/json.hpp)
foreach(required IN LISTS required_files)
  if(NOT EXISTS "${RTK_THIRD_PARTY}/${required}")
    message(FATAL_ERROR "Missing dependency ${required}. Run tools/bootstrap-deps.ps1.")
  endif()
endforeach()
add_library(rtk_eigen INTERFACE)
add_library(Eigen3::Eigen ALIAS rtk_eigen)
target_include_directories(rtk_eigen SYSTEM INTERFACE "${RTK_THIRD_PARTY}/eigen-3.4.0")
target_compile_definitions(rtk_eigen INTERFACE EIGEN_MPL2_ONLY)
add_library(rtk_json INTERFACE)
add_library(nlohmann_json::nlohmann_json ALIAS rtk_json)
target_include_directories(rtk_json SYSTEM INTERFACE "${RTK_THIRD_PARTY}/json/single_include")

add_library(rtk_build_options INTERFACE)
target_compile_options(rtk_build_options INTERFACE
  $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall;-Wextra;-Wpedantic;-Wconversion;-Wshadow;-fno-fast-math>
  $<$<CXX_COMPILER_ID:MSVC>:/W4;/permissive-;/fp:precise>)

add_library(rtk_core STATIC src/core/gnss_time.cpp src/core/satellite_id.cpp src/core/signal_id.cpp
    src/core/time_system.cpp src/core/coordinates.cpp)
add_library(rtk::core ALIAS rtk_core)
target_include_directories(rtk_core PUBLIC "${PROJECT_SOURCE_DIR}/include")
target_link_libraries(rtk_core PUBLIC Eigen3::Eigen PRIVATE rtk_build_options)

add_library(rtk_navigation STATIC src/navigation/satellite_state.cpp src/navigation/store.cpp src/navigation/orbit_catalog.cpp)
add_library(rtk::navigation ALIAS rtk_navigation)
target_link_libraries(rtk_navigation PUBLIC rtk::core PRIVATE rtk_build_options)

add_library(rtk_decode STATIC src/decode/novatel.cpp src/decode/rinex_observation.cpp src/decode/rinex_navigation.cpp src/decode/events.cpp)
add_library(rtk::decode ALIAS rtk_decode)
target_link_libraries(rtk_decode PUBLIC rtk::navigation PRIVATE rtk_build_options)

add_library(rtk_models STATIC src/models/receiver_model.cpp src/models/double_difference.cpp src/models/signal_profile.cpp src/models/dd_ionosphere.cpp)
add_library(rtk::models ALIAS rtk_models)
target_link_libraries(rtk_models PUBLIC rtk::navigation rtk::core rtk::decode PRIVATE rtk_build_options)

add_library(rtk_sync STATIC src/sync/epoch_pairer.cpp)
add_library(rtk::sync ALIAS rtk_sync)
target_link_libraries(rtk_sync PUBLIC rtk::decode rtk::core nlohmann_json::nlohmann_json PRIVATE rtk_build_options)

add_library(rtk_quality STATIC src/quality/arc_tracker.cpp src/quality/reference_selector.cpp)
add_library(rtk::quality ALIAS rtk_quality)
target_link_libraries(rtk_quality PUBLIC rtk::models rtk::decode rtk::core PRIVATE rtk_build_options)

add_library(rtk_estimation STATIC src/estimation/weighted_ls.cpp src/estimation/spp.cpp src/estimation/code_differential.cpp src/estimation/float_wls.cpp src/estimation/state_layout.cpp src/estimation/float_filter.cpp)
add_library(rtk::estimation ALIAS rtk_estimation)
target_link_libraries(rtk_estimation PUBLIC rtk::quality rtk::sync rtk::models rtk::navigation rtk::core rtk::decode PRIVATE rtk_build_options)

add_library(rtk_ambiguity STATIC src/ambiguity/lambda.cpp src/ambiguity/conditional_fix.cpp
    src/ambiguity/fix_candidates.cpp src/ambiguity/fix_validator.cpp)
add_library(rtk::ambiguity ALIAS rtk_ambiguity)
target_link_libraries(rtk_ambiguity PUBLIC rtk::estimation rtk::core Eigen3::Eigen PRIVATE rtk_build_options)

add_library(rtk_engine STATIC src/engine/solve_config.cpp src/engine/solve_output.cpp src/engine/solution_writer.cpp src/engine/epoch_processor.cpp src/engine/offline_solver.cpp src/engine/tcp_stream.cpp src/io/oem_file_source.cpp src/io/preparation_writer.cpp src/io/tcp_source.cpp)
add_library(rtk::engine ALIAS rtk_engine)
target_link_libraries(rtk_engine PUBLIC rtk::ambiguity rtk::estimation rtk::quality rtk::sync rtk::models rtk::decode nlohmann_json::nlohmann_json PRIVATE rtk_build_options)
find_package(Threads REQUIRED)
target_link_libraries(rtk_engine PUBLIC Threads::Threads)
if(WIN32)
  target_link_libraries(rtk_engine PUBLIC ws2_32)
endif()

add_executable(rtk_cli apps/rtk_cli.cpp apps/rinex_inspect.cpp apps/navigation_inspect.cpp)
target_compile_definitions(rtk_cli PRIVATE RTK_PROGRAM_VERSION="${PROJECT_VERSION}")
target_link_libraries(rtk_cli PRIVATE rtk::engine rtk::estimation rtk::quality rtk::sync rtk::decode nlohmann_json::nlohmann_json rtk_build_options)
set_target_properties(rtk_cli PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")

if(MINGW)
  get_filename_component(RTK_MINGW_RUNTIME_DIR "${CMAKE_CXX_COMPILER}" DIRECTORY)
  foreach(RTK_RUNTIME_DLL IN ITEMS libgcc_s_seh-1.dll libstdc++-6.dll libwinpthread-1.dll)
    add_custom_command(TARGET rtk_cli POST_BUILD
      COMMAND ${CMAKE_COMMAND} -E copy_if_different
        "${RTK_MINGW_RUNTIME_DIR}/${RTK_RUNTIME_DLL}"
        "$<TARGET_FILE_DIR:rtk_cli>/${RTK_RUNTIME_DLL}"
      VERBATIM)
  endforeach()
endif()
