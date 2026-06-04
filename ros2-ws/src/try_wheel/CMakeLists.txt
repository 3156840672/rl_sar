cmake_minimum_required(VERSION 3.8)
project(try_wheel)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# --- User-configurable options ---
set(REAL_ROBOT ON)          # ON=real robot, OFF=simulation
set(AUTO ON)
set(ROBOT_TYPE TOE_1)       # TOE_1, TOE_3
set(CONTEST_TYPE BARRIER)   # SPEED, BARRIER, FIELD
set(SENSOR_TYPE RADAR)      # CAMERA, RADAR
option(LOMO_MODE "Use LOMO RL only" ON)

# --- RL deployment mode ---
if(LOMO_MODE)
  add_definitions(-DRL_MODE_LOMO)
  message(STATUS "RL deployment: LOMO")
else()
  add_definitions(-DRL_MODE_JJP)
  message(STATUS "RL deployment: JJP")
endif()

# --- Validation ---
if(NOT DEFINED ROBOT_TYPE)
  message(FATAL_ERROR "Must define ROBOT_TYPE")
endif()
if(NOT DEFINED CONTEST_TYPE)
  message(FATAL_ERROR "Must define CONTEST_TYPE")
endif()

# --- Find ROS2 packages ---
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2 REQUIRED)
find_package(motor_ros REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)

# --- Get current directory ---
get_filename_component(CURRENT_DIR "${CMAKE_CURRENT_SOURCE_DIR}" ABSOLUTE)

# --- MNN ---
set(MNN_INCLUDE_DIRS "${CURRENT_DIR}/MNN/include")
set(MNN_LIBRARIES "${CURRENT_DIR}/MNN/libMNN.so")

# --- Source files ---
file(GLOB DOG_SRCS
  "src/FSM/*.cpp"
  "src/control/*.cpp"
  "src/common/*.cpp"
  "src/interface/KeyBoard.cpp"
  "src/interface/WirelessHandle.cpp"
)

if(REAL_ROBOT)
  add_definitions(-DCOMPILE_WITH_REAL_ROBOT)
  if(${ROBOT_TYPE} STREQUAL "TOE_1")
    list(APPEND DOG_SRCS "src/interface/IOROS_lz.cpp")
  elseif(${ROBOT_TYPE} STREQUAL "TOE_3")
    list(APPEND DOG_SRCS "src/interface/IOROS_dm.cpp")
  endif()
else()
  list(APPEND DOG_SRCS "src/interface/IOMujoco.cpp")
  find_package(glfw3 REQUIRED)
  link_directories(${CURRENT_DIR}/mujoco-3.2.5/lib ${CURRENT_DIR}/mujoco-3.2.5/simulate)
endif()

# --- Robot type ---
if(${ROBOT_TYPE} STREQUAL "TOE_1")
  add_definitions(-DROBOT_TYPE_T1)
elseif(${ROBOT_TYPE} STREQUAL "TOE_3")
  add_definitions(-DROBOT_TYPE_T3)
else()
  message(FATAL_ERROR "[CMake ERROR] Invalid ROBOT_TYPE")
endif()

# --- Contest type ---
if(${CONTEST_TYPE} STREQUAL "SPEED")
  add_definitions(-DCONTEST_TYPE_SPEED)
elseif(${CONTEST_TYPE} STREQUAL "BARRIER")
  add_definitions(-DCONTEST_TYPE_BARRIER)
elseif(${CONTEST_TYPE} STREQUAL "FIELD")
  add_definitions(-DCONTEST_TYPE_FIELD)
else()
  message(FATAL_ERROR "[CMake ERROR] Invalid CONTEST_TYPE")
endif()

# --- Sensor type ---
if(${SENSOR_TYPE} STREQUAL "CAMERA")
  add_definitions(-DSENSOR_TYPE_CAMERA)
elseif(${SENSOR_TYPE} STREQUAL "RADAR")
  add_definitions(-DSENSOR_TYPE_RADAR)
else()
  message(FATAL_ERROR "[CMake ERROR] Invalid SENSOR_TYPE")
endif()

# --- Auto mode ---
if(AUTO)
  add_definitions(-DAUTO_REAL_ROBOT)
endif()


# --- Include directories ---
include_directories(
  include
  include/FSM
  include/common
  include/control
  include/interface
  include/message
  include/communication
  ${MNN_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
  ${CURRENT_DIR}/mujoco-3.2.5/include
)
if(NOT REAL_ROBOT)
  include_directories(
    ${CURRENT_DIR}/mujoco-3.2.5/simulate
    ${CURRENT_DIR}/mujoco-3.2.5/include
    ${CURRENT_DIR}/imgui
    ${CURRENT_DIR}/imgui/backends
  )
endif()

# --- Build executables ---
if(REAL_ROBOT)
  add_executable(dogreal ${DOG_SRCS} mainreal.cpp)
  ament_target_dependencies(dogreal
    rclcpp sensor_msgs geometry_msgs std_msgs tf2_ros tf2 motor_ros
  )
  target_link_libraries(dogreal
    yaml-cpp
    pthread
    ${MNN_LIBRARIES}
  )
else()
  add_executable(dogsim ${DOG_SRCS} main.cpp)
  ament_target_dependencies(dogsim
    rclcpp sensor_msgs geometry_msgs std_msgs tf2_ros tf2 motor_ros
  )
  target_link_libraries(dogsim
    ${MNN_LIBRARIES}
    ${CURRENT_DIR}/mujoco-3.2.5/lib/libmujoco.so
    GL GLU
    glfw
    pthread
    yaml-cpp
  )
endif()

# --- Install ---
if(REAL_ROBOT)
  install(TARGETS dogreal
    DESTINATION lib/${PROJECT_NAME}
  )
else()
  install(TARGETS dogsim
    DESTINATION lib/${PROJECT_NAME}
  )
endif()

install(DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

ament_package()
