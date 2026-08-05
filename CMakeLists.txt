cmake_minimum_required(VERSION 3.21 FATAL_ERROR)

# Set C++ standard
set(CMAKE_CXX_STANDARD 20 CACHE STRING "C++ standard to be used")
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Project declaration
project(
  HeavyTop
  VERSION 1.0.0
  DESCRIPTION "Assembles and solves a full turbine assembly with defined torque and pitch control"
  LANGUAGES CXX
)

# Input variable for Kynema installation directory
set(KYNEMA_DIR "" CACHE PATH "Path to Kynema installation directory")

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")

# Set Kynema_DIR hint for find_package
if(KYNEMA_DIR)
  list(APPEND CMAKE_PREFIX_PATH "${KYNEMA_DIR}")
  list(APPEND CMAKE_PREFIX_PATH "${KYNEMA_DIR}/lib/cmake")
  set(Kynema_DIR "${KYNEMA_DIR}/lib/cmake/KynemaFMB")
endif()

if(YAML_CPP_DIR)
  list(APPEND CMAKE_PREFIX_PATH "${YAML_CPP_DIR}")
  list(APPEND CMAKE_PREFIX_PATH "${YAML_CPP_DIR}/lib")
  list(APPEND CMAKE_PREFIX_PATH "${YAML_CPP_DIR}/share/cmake")
endif()

list(APPEND CMAKE_MODULE_PATH "${CMAKE_SOURCE_DIR}/cmake")

find_package(KynemaFMB REQUIRED)
find_package(yaml-cpp REQUIRED)

if(TARGET yaml-cpp::yaml-cpp)
  set(YAML_CPP_TARGET yaml-cpp::yaml-cpp)
elseif(TARGET yaml-cpp)
  set(YAML_CPP_TARGET yaml-cpp)
else()
  message(FATAL_ERROR "yaml-cpp package found, but no supported imported target was exported")
endif()

add_executable(drone)
target_link_libraries(drone PRIVATE KynemaFMB::kynema_fmb_library ${YAML_CPP_TARGET})
target_sources(drone PRIVATE main.cpp drone_controller.cpp drone_dynamics.cpp drone_aero.cpp)
