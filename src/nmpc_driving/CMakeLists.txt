cmake_minimum_required(VERSION 3.16)
project(nmpc_driving C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(ackermann_msgs REQUIRED)
find_package(nmpc_driving_msgs REQUIRED)

set(ACADOS_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../extern/acados" CACHE PATH "acados install prefix")
set(GEN_DIR "${CMAKE_CURRENT_SOURCE_DIR}/generated")
if(NOT EXISTS "${GEN_DIR}/acados_solver_nmpc.h")
  message(FATAL_ERROR "No generated solver in ${GEN_DIR}: run `pixi run codegen` first")
endif()

# acados-generated C code, minus its example mains
file(GLOB_RECURSE GEN_SRC CONFIGURE_DEPENDS "${GEN_DIR}/*.c")
list(FILTER GEN_SRC EXCLUDE REGEX "/main_[^/]*\\.c$")

find_library(ACADOS_LIB acados PATHS "${ACADOS_DIR}/lib" NO_DEFAULT_PATH REQUIRED)
find_library(HPIPM_LIB hpipm PATHS "${ACADOS_DIR}/lib" NO_DEFAULT_PATH REQUIRED)
find_library(BLASFEO_LIB blasfeo PATHS "${ACADOS_DIR}/lib" NO_DEFAULT_PATH REQUIRED)

add_library(nmpc_driving STATIC src/nmpc.cpp ${GEN_SRC})
target_include_directories(nmpc_driving
  PUBLIC include
  PRIVATE "${GEN_DIR}"
    "${ACADOS_DIR}/include"
    "${ACADOS_DIR}/include/acados"
    "${ACADOS_DIR}/include/blasfeo/include"
    "${ACADOS_DIR}/include/hpipm/include")
target_link_libraries(nmpc_driving PUBLIC ${ACADOS_LIB} ${HPIPM_LIB} ${BLASFEO_LIB} m)
# libacados.so has no rpath of its own; DT_RPATH (unlike RUNPATH) also covers
# its dependencies (hpipm, blasfeo), so `ros2 run` works without LD_LIBRARY_PATH.
target_link_options(nmpc_driving PUBLIC -Wl,--disable-new-dtags)
set_target_properties(nmpc_driving PROPERTIES POSITION_INDEPENDENT_CODE ON)

# Solve-time benchmark (issue #3). The BLASFEO target is the first TARGET_ define
# in the installed blasfeo_target.h.
file(STRINGS "${ACADOS_DIR}/include/blasfeo/include/blasfeo_target.h" BLASFEO_TARGET_LINE
  REGEX "^#define TARGET_" LIMIT_COUNT 1)
string(REGEX REPLACE "^#define TARGET_" "" BLASFEO_TARGET "${BLASFEO_TARGET_LINE}")
add_executable(solve_bench bench/solve_bench.cpp)
target_include_directories(solve_bench PRIVATE test "${GEN_DIR}")
target_compile_definitions(solve_bench PRIVATE NMPC_BLASFEO_TARGET="${BLASFEO_TARGET}")
target_link_libraries(solve_bench nmpc_driving)
set_target_properties(solve_bench PROPERTIES BUILD_RPATH "${ACADOS_DIR}/lib")

# ROS 2 node (#1)
set(NODE_DEPS rclcpp nav_msgs std_msgs ackermann_msgs nmpc_driving_msgs)
add_executable(nmpc_node src/nmpc_node.cpp)
target_include_directories(nmpc_node PRIVATE "${GEN_DIR}")
target_link_libraries(nmpc_node nmpc_driving)
ament_target_dependencies(nmpc_node ${NODE_DEPS})
set_target_properties(nmpc_node PROPERTIES BUILD_RPATH "${ACADOS_DIR}/lib" INSTALL_RPATH "${ACADOS_DIR}/lib")
install(TARGETS nmpc_node DESTINATION lib/${PROJECT_NAME})
install(FILES config/vehicle.yaml DESTINATION share/${PROJECT_NAME}/config)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_closed_loop test/test_closed_loop.cpp TIMEOUT 120)
  target_include_directories(test_closed_loop PRIVATE "${GEN_DIR}")
  target_link_libraries(test_closed_loop nmpc_driving)
  set_target_properties(test_closed_loop PROPERTIES BUILD_RPATH "${ACADOS_DIR}/lib")

  find_package(launch_testing_ament_cmake REQUIRED)
  add_executable(fake_plant test/fake_plant.cpp)
  target_include_directories(fake_plant PRIVATE test "${GEN_DIR}")
  target_link_libraries(fake_plant nmpc_driving)
  ament_target_dependencies(fake_plant ${NODE_DEPS})
  set_target_properties(fake_plant PROPERTIES BUILD_RPATH "${ACADOS_DIR}/lib")
  add_launch_test(test/test_node_launch.py TIMEOUT 60
    ENV ROS_DOMAIN_ID=41 NMPC_NODE=$<TARGET_FILE:nmpc_node> FAKE_PLANT=$<TARGET_FILE:fake_plant>)
endif()

ament_package()
