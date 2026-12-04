cmake_minimum_required(VERSION 3.16)
project(nmpc_driving C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)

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
set_target_properties(nmpc_driving PROPERTIES POSITION_INDEPENDENT_CODE ON)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_closed_loop test/test_closed_loop.cpp TIMEOUT 120)
  target_include_directories(test_closed_loop PRIVATE "${GEN_DIR}")
  target_link_libraries(test_closed_loop nmpc_driving)
  set_target_properties(test_closed_loop PROPERTIES BUILD_RPATH "${ACADOS_DIR}/lib")
endif()

ament_package()
