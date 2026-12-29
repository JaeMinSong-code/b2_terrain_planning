cmake_minimum_required(VERSION 3.18)
project(b2_terrain_planner LANGUAGES C CXX)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
option(B2_TERRAIN_STANDALONE "Build the CPU planner without ROS or GPU dependencies" OFF)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
set(B2_CONFIG_SOURCE "${CMAKE_CURRENT_SOURCE_DIR}/config/b2_terrain.yaml")
set(B2_CONFIG_GENERATOR "${CMAKE_CURRENT_SOURCE_DIR}/scripts/generate_config.py")
set(B2_GENERATED_CONFIG_DIR "${CMAKE_CURRENT_BINARY_DIR}/config")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
    "${B2_CONFIG_SOURCE}" "${B2_CONFIG_GENERATOR}")
execute_process(
    COMMAND "${Python3_EXECUTABLE}" "${B2_CONFIG_GENERATOR}"
        --input "${B2_CONFIG_SOURCE}" --output-dir "${B2_GENERATED_CONFIG_DIR}"
    RESULT_VARIABLE B2_CONFIG_RESULT ERROR_VARIABLE B2_CONFIG_ERROR)
if(NOT B2_CONFIG_RESULT STREQUAL "0")
    message(FATAL_ERROR "B2 config generation failed (Python3 and PyYAML required): ${B2_CONFIG_ERROR}")
endif()
# PC4와 PC5는 같은 ROS 타입과 필터 형상을 사용한다. PC4에는 solver가 필요 없다.
option(B2_TERRAIN_INPUT_ONLY "Install only locomotion messages and LiDAR input resources" OFF)
if(NOT B2_TERRAIN_STANDALONE)
    find_package(ament_cmake REQUIRED)
    find_package(std_msgs REQUIRED)
    find_package(geometry_msgs REQUIRED)
    find_package(rosidl_default_generators REQUIRED)
    rosidl_generate_interfaces(${PROJECT_NAME}
        "msg/LocomotionPlan.msg"
        "msg/LocomotionState.msg"
        DEPENDENCIES std_msgs geometry_msgs)
    ament_export_dependencies(rosidl_default_runtime)
endif()
install(DIRECTORY model DESTINATION share/${PROJECT_NAME})
install(FILES scripts/elevation_common.py scripts/elevation_self_filter.py
    DESTINATION lib/${PROJECT_NAME})
if(B2_TERRAIN_INPUT_ONLY)
    install(FILES "${B2_GENERATED_CONFIG_DIR}/elevation_input_real.yaml"
        DESTINATION share/${PROJECT_NAME}/config)
    ament_package()
    return()
endif()

find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(yaml-cpp REQUIRED)
find_package(Threads REQUIRED)
set(BLA_SIZEOF_INTEGER 4)
find_package(LAPACK REQUIRED)
# PC5는 workspace 공통 라이브러리만 사용한다.
set(RBQ_DEPLOY_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../rbq_deploy_ws" CACHE PATH "RBQ deploy sources")
include("${CMAKE_CURRENT_SOURCE_DIR}/../../../third_party/cmake/RbqThirdParty.cmake")
rbq_use_dynamics()
find_package(PkgConfig REQUIRED)
pkg_check_modules(TINYXML2 REQUIRED IMPORTED_TARGET tinyxml2)
if(NOT RBDL_URDFREADER_FOUND)
    message(FATAL_ERROR "RBDL URDF reader is required")
endif()
find_path(OSQP_INCLUDE_DIR osqp.h PATH_SUFFIXES osqp REQUIRED)
find_library(OSQP_LIBRARY osqp REQUIRED)
include(CheckCSourceCompiles)
set(CMAKE_REQUIRED_INCLUDES "${OSQP_INCLUDE_DIR}")
set(CMAKE_REQUIRED_LIBRARIES "${OSQP_LIBRARY}")
check_c_source_compiles("#include <osqp.h>
int main(void) { OSQPWorkspace *w = 0; OSQPData d; OSQPSettings s;
  _Static_assert(sizeof(c_float) == sizeof(double), \"OSQP double precision required\");
  osqp_set_default_settings(&s); s.time_limit = 1.0;
  return osqp_setup(&w, &d, &s); }" OSQP_COMPATIBLE_API)
if(NOT OSQP_COMPATIBLE_API)
    message(FATAL_ERROR "OSQP 0.6.x double-precision C API with PROFILING is required (validated: 0.6.3)")
endif()
unset(CMAKE_REQUIRED_INCLUDES)
unset(CMAKE_REQUIRED_LIBRARIES)

# 생성 C 소스를 배포한다. CasADi는 불필요하며 Python은 설정 생성 빌드에만 사용한다.
add_library(tamols_kernels SHARED development/generated/tamols_kernels.c)
target_include_directories(tamols_kernels PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/development/generated>)
target_link_libraries(tamols_kernels PRIVATE m)
add_library(tamols_sqp SHARED src/planner.cpp src/terrain.cpp src/robot_model.cpp src/dense_svd.cpp
    src/support_patch.cpp src/solver_diagnostics.cpp)
target_include_directories(tamols_sqp PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include/${PROJECT_NAME}> PRIVATE ${OSQP_INCLUDE_DIR} ${RBDL_INCLUDE_DIR})
target_link_libraries(tamols_sqp PUBLIC Eigen3::Eigen PRIVATE yaml-cpp Threads::Threads tamols_kernels ${OSQP_LIBRARY} ${LAPACK_LIBRARIES}
    ${RBDL_LIBRARY} ${RBDL_URDFREADER_LIBRARY} PkgConfig::TINYXML2)
add_executable(tamols_solve src/solve_main.cpp)
target_link_libraries(tamols_solve PRIVATE tamols_sqp yaml-cpp)
target_compile_definitions(tamols_solve PRIVATE
    B2_BUILD_MODEL_PATH="${CMAKE_CURRENT_SOURCE_DIR}/model/unitree_b2/b2.urdf")
set_target_properties(tamols_solve PROPERTIES INSTALL_RPATH "$ORIGIN/..")
set_target_properties(tamols_sqp PROPERTIES INSTALL_RPATH "$ORIGIN;${RBQ_NATIVE_PREFIX}/lib")
install(TARGETS tamols_sqp tamols_kernels
    EXPORT export_${PROJECT_NAME}
    LIBRARY DESTINATION lib
    INCLUDES DESTINATION include/${PROJECT_NAME})
install(TARGETS tamols_solve DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(DIRECTORY "${B2_GENERATED_CONFIG_DIR}/" DESTINATION share/${PROJECT_NAME}/config)
install(DIRECTORY scripts/ DESTINATION share/${PROJECT_NAME}/scripts USE_SOURCE_PERMISSIONS
    PATTERN "__pycache__" EXCLUDE)
# 통합 개발 PC에서만 시뮬레이션용 입력 어댑터를 함께 제공한다.
set(B2_INPUT_ADAPTER "${RBQ_DEPLOY_ROOT}/scripts/_internal/elevation_input_adapter.py")
if(EXISTS "${B2_INPUT_ADAPTER}")
    install(PROGRAMS "${B2_INPUT_ADAPTER}" DESTINATION lib/${PROJECT_NAME})
endif()
install(PROGRAMS scripts/elevation_mapping_runner.py
    scripts/flat_elevation_map.py
    DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/b2_elevation_map.py scripts/b2_elevation_kernels.py
    DESTINATION lib/${PROJECT_NAME})

include(CTest)
if(BUILD_TESTING)
    add_executable(solver_diagnostics_test development/tests/solver_diagnostics_test.cpp)
    target_compile_definitions(solver_diagnostics_test PRIVATE
        B2_BUILD_MODEL_PATH="${CMAKE_CURRENT_SOURCE_DIR}/model/unitree_b2/b2.urdf")
    target_link_libraries(solver_diagnostics_test PRIVATE tamols_sqp)
    add_test(NAME solver_diagnostics_test COMMAND solver_diagnostics_test)
    set_tests_properties(solver_diagnostics_test PROPERTIES
        ENVIRONMENT "OPENBLAS_NUM_THREADS=1;OMP_NUM_THREADS=1;LD_LIBRARY_PATH=$<TARGET_FILE_DIR:tamols_sqp>:$ENV{LD_LIBRARY_PATH}")
    add_executable(foothold_diagnostics_test development/tests/foothold_diagnostics_test.cpp)
    target_link_libraries(foothold_diagnostics_test PRIVATE tamols_sqp)
    add_test(NAME foothold_diagnostics_test COMMAND foothold_diagnostics_test)
    set_tests_properties(foothold_diagnostics_test PROPERTIES
        ENVIRONMENT "OPENBLAS_NUM_THREADS=1;OMP_NUM_THREADS=1;LD_LIBRARY_PATH=$<TARGET_FILE_DIR:tamols_sqp>:$ENV{LD_LIBRARY_PATH}")
    add_executable(lateral_separation_test development/tests/lateral_separation_test.cpp)
    target_link_libraries(lateral_separation_test PRIVATE tamols_sqp)
    add_test(NAME lateral_separation_test COMMAND lateral_separation_test)
    add_executable(terrain_pipeline_test development/tests/terrain_pipeline_test.cpp)
    target_link_libraries(terrain_pipeline_test PRIVATE tamols_sqp tamols_kernels)
    add_test(NAME terrain_pipeline_test COMMAND terrain_pipeline_test)
    set_tests_properties(terrain_pipeline_test PROPERTIES
        ENVIRONMENT "OPENBLAS_NUM_THREADS=1;OMP_NUM_THREADS=1;LD_LIBRARY_PATH=$<TARGET_FILE_DIR:tamols_sqp>:$ENV{LD_LIBRARY_PATH}")
    add_test(NAME config_generation_test COMMAND "${Python3_EXECUTABLE}"
        "${CMAKE_CURRENT_SOURCE_DIR}/development/tests/config_generation_test.py")
    add_executable(touchdown_stop_test development/tests/touchdown_stop_test.cpp)
    target_compile_definitions(touchdown_stop_test PRIVATE
        B2_BUILD_MODEL_PATH="${CMAKE_CURRENT_SOURCE_DIR}/model/unitree_b2/b2.urdf")
    target_link_libraries(touchdown_stop_test PRIVATE tamols_sqp)
    add_test(NAME touchdown_stop_test COMMAND touchdown_stop_test)
    add_executable(support_combination_test development/tests/support_combination_test.cpp)
    target_include_directories(support_combination_test PRIVATE development/generated)
    target_compile_definitions(support_combination_test PRIVATE
        B2_BUILD_MODEL_PATH="${CMAKE_CURRENT_SOURCE_DIR}/model/unitree_b2/b2.urdf")
    target_link_libraries(support_combination_test PRIVATE tamols_sqp tamols_kernels)
    add_test(NAME support_combination_test COMMAND support_combination_test)
    add_executable(committed_swing_test development/tests/committed_swing_test.cpp)
    target_link_libraries(committed_swing_test PRIVATE tamols_sqp)
    add_test(NAME committed_swing_test COMMAND committed_swing_test)
    add_executable(swing_reference_test development/tests/swing_reference_test.cpp)
    target_link_libraries(swing_reference_test PRIVATE tamols_sqp)
    add_test(NAME swing_reference_test COMMAND swing_reference_test)
    add_executable(support_patch_test development/tests/support_patch_test.cpp)
    target_link_libraries(support_patch_test PRIVATE tamols_sqp)
    add_test(NAME support_patch_test COMMAND support_patch_test)
    add_executable(swing_terrain_test development/tests/swing_terrain_test.cpp)
    target_link_libraries(swing_terrain_test PRIVATE tamols_sqp)
    add_test(NAME swing_terrain_test COMMAND swing_terrain_test)
    add_executable(terrain_reuse_test development/tests/terrain_reuse_test.cpp)
    target_link_libraries(terrain_reuse_test PRIVATE tamols_sqp)
    add_test(NAME terrain_reuse_test COMMAND terrain_reuse_test)
    add_executable(terrain_validity_test development/tests/terrain_validity_test.cpp)
    target_link_libraries(terrain_validity_test PRIVATE tamols_sqp)
    add_test(NAME terrain_validity_test COMMAND terrain_validity_test)
    # ROS overlay의 설치본보다 방금 빌드한 라이브러리로 시험한다.
    set_tests_properties(touchdown_stop_test support_combination_test committed_swing_test support_patch_test swing_terrain_test terrain_reuse_test terrain_validity_test PROPERTIES
        ENVIRONMENT "OPENBLAS_NUM_THREADS=1;OMP_NUM_THREADS=1;LD_LIBRARY_PATH=$<TARGET_FILE_DIR:tamols_sqp>:$ENV{LD_LIBRARY_PATH}")
endif()

if(NOT B2_TERRAIN_STANDALONE)
    find_package(rclcpp REQUIRED)
    find_package(nav_msgs REQUIRED)
    find_package(grid_map_msgs REQUIRED)
    find_package(visualization_msgs REQUIRED)
    if(BUILD_TESTING)
        add_test(NAME flat_map_test COMMAND /usr/bin/python3
            ${CMAKE_CURRENT_SOURCE_DIR}/development/tests/flat_map_test.py)
    endif()

    # 지형 플래너 ROS 노드: elevation map + WBC 상태 구독 → Solve → LocomotionPlan 발행.
    add_executable(terrain_planner_node src/terrain_planner_node.cpp)
    target_compile_definitions(terrain_planner_node PRIVATE
        B2_BUILD_MODEL_PATH="${CMAKE_CURRENT_SOURCE_DIR}/model/unitree_b2/b2.urdf")
    ament_target_dependencies(terrain_planner_node
        rclcpp std_msgs geometry_msgs nav_msgs grid_map_msgs visualization_msgs)
    rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} rosidl_typesupport_cpp)
    target_link_libraries(terrain_planner_node tamols_sqp ${cpp_typesupport_target})
    if(BUILD_TESTING)
        add_executable(planner_retry_test development/tests/planner_retry_test.cpp)
        target_compile_definitions(planner_retry_test PRIVATE
            B2_BUILD_MODEL_PATH="${CMAKE_CURRENT_SOURCE_DIR}/model/unitree_b2/b2.urdf")
        ament_target_dependencies(planner_retry_test
            rclcpp std_msgs geometry_msgs nav_msgs grid_map_msgs visualization_msgs)
        target_link_libraries(planner_retry_test tamols_sqp ${cpp_typesupport_target})
        add_test(NAME planner_retry_test COMMAND planner_retry_test)
        if(EXISTS "${B2_INPUT_ADAPTER}")
            add_test(NAME elevation_input_adapter_test COMMAND ${Python3_EXECUTABLE}
                ${CMAKE_CURRENT_SOURCE_DIR}/development/tests/elevation_input_adapter_test.py)
        endif()
        set_tests_properties(planner_retry_test PROPERTIES TIMEOUT 20
            ENVIRONMENT "ROS_DOMAIN_ID=189;ROS_LOCALHOST_ONLY=1;ROS_LOG_DIR=/tmp/planner-retry-test;OPENBLAS_NUM_THREADS=1;OMP_NUM_THREADS=1;LD_LIBRARY_PATH=$<TARGET_FILE_DIR:tamols_sqp>:$ENV{LD_LIBRARY_PATH}")
    endif()
    set_target_properties(terrain_planner_node PROPERTIES INSTALL_RPATH "$ORIGIN/..")
    install(TARGETS terrain_planner_node DESTINATION lib/${PROJECT_NAME})

    ament_export_include_directories(include)
    ament_export_libraries(tamols_sqp)
    ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
    ament_export_dependencies(Eigen3)
    ament_package()
endif()
