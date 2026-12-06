cmake_minimum_required(VERSION 3.22)
project(RoboGuard LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(Eigen3 3.4 CONFIG REQUIRED)
option(ROBOGUARD_BUILD_PYTHON "Build the Python extension and its tests" ON)

add_library(roboguard_core STATIC
    core/src/types.cpp
    core/src/watchdog.cpp
    core/src/fsm.cpp
    core/src/safety_filter.cpp
    core/src/guardrail_pipeline.cpp)
set_target_properties(roboguard_core PROPERTIES OUTPUT_NAME roboguard POSITION_INDEPENDENT_CODE ON)
target_include_directories(roboguard_core PUBLIC core/include)
target_link_libraries(roboguard_core PUBLIC Eigen3::Eigen)
target_compile_features(roboguard_core PUBLIC cxx_std_20)
target_compile_definitions(roboguard_core PUBLIC EIGEN_RUNTIME_NO_MALLOC)
target_compile_options(roboguard_core PUBLIC -Wall -Wextra -Wpedantic -Werror)

if(ROBOGUARD_BUILD_PYTHON)
    find_package(Python 3 COMPONENTS Interpreter Development.Module REQUIRED)
    find_package(pybind11 CONFIG REQUIRED)
    pybind11_add_module(roboguard_py NO_EXTRAS bindings/python/module.cpp)
    target_link_libraries(roboguard_py PRIVATE roboguard_core)
    configure_file(bindings/python/roboguard_telemetry.py roboguard_telemetry.py COPYONLY)
endif()

add_executable(roboguard_bench core/bench/bench.cpp)
target_link_libraries(roboguard_bench PRIVATE roboguard_core)

include(CTest)
if(BUILD_TESTING)
    find_package(GTest CONFIG REQUIRED)
    add_executable(roboguard_smoke core/tests/smoke.cpp core/tests/guardrail_test.cpp)
    target_link_libraries(roboguard_smoke PRIVATE roboguard_core GTest::gtest_main)
    include(GoogleTest)
    gtest_discover_tests(roboguard_smoke)
    add_executable(allocation_test core/tests/allocation_test.cpp)
    target_link_libraries(allocation_test PRIVATE roboguard_core GTest::gtest_main)
    foreach(symbol IN ITEMS malloc calloc realloc aligned_alloc posix_memalign)
        target_link_options(allocation_test PRIVATE "LINKER:--wrap=${symbol}")
    endforeach()
    gtest_discover_tests(allocation_test)
    if(ROBOGUARD_BUILD_PYTHON)
        add_test(NAME Python.Stage2Telemetry
            COMMAND "${CMAKE_COMMAND}" -E env "PYTHONPATH=$<TARGET_FILE_DIR:roboguard_py>"
                    "${Python_EXECUTABLE}" -m pytest -q -p no:cacheprovider telemetry/tests)
        set_tests_properties(Python.Stage2Telemetry PROPERTIES
            WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}")
        add_test(NAME Python.Reference
            COMMAND "${Python_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/core/tests/reference.py"
                    "$<TARGET_FILE_DIR:roboguard_py>")
        add_test(NAME Python.Import
            COMMAND "${Python_EXECUTABLE}" -I -c
                "import sys; sys.path.insert(0, sys.argv[1]); import roboguard_py"
                "$<TARGET_FILE_DIR:roboguard_py>")
    endif()
endif()

option(ROBOGUARD_BUILD_UR5E "Build the native MuJoCo UR5e experiment" OFF)
if(ROBOGUARD_BUILD_UR5E)
    set(MUJOCO_ROOT "$ENV{HOME}/opt/mujoco-4.0.1" CACHE PATH "MuJoCo 4.0.1 SDK root")
    add_subdirectory(adapters/ur5e_mujoco)
    if(BUILD_TESTING AND ROBOGUARD_BUILD_PYTHON)
        add_test(NAME Python.Stage3Chaos
            COMMAND "${CMAKE_COMMAND}" -E env "ROBOGUARD_TRIAL=$<TARGET_FILE:ur5e_trial>"
                    "PYTHONPATH=$<TARGET_FILE_DIR:roboguard_py>"
                    "${Python_EXECUTABLE}" -m pytest -q -p no:cacheprovider chaos/tests)
        set_tests_properties(Python.Stage3Chaos PROPERTIES WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}")
    endif()
endif()

option(ROBOGUARD_BUILD_GO2 "Build the native Go2 SIL plant" OFF)
if(ROBOGUARD_BUILD_GO2)
    set(MUJOCO_ROOT "$ENV{HOME}/opt/mujoco-4.0.1" CACHE PATH "MuJoCo 4.0.1 SDK root")
    include(adapters/go2_ros2/native.cmake)
endif()
