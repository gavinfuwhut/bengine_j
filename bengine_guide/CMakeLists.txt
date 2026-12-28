cmake_minimum_required(VERSION 3.0.2)
project(bengine_guide)

set(CMAKE_CXX_STANDARD 11)
# set(SIMULATION OFF)         # Use Gazebo or not, ON or OFF
# set(REAL_ROBOT ON)          # Link real robot or not, ON or OFF
set(SIMULATION ON)         # Use Gazebo or not, ON or OFF
set(REAL_ROBOT OFF)          # Link real robot or not, ON or OFF
set(DEBUG ON)              # Use debug functions or not, ON or OFF
# set(MOVE_BASE OFF)               # Need move_base or not, ON or OFF 


if(((SIMULATION) AND (REAL_ROBOT)) OR ((NOT SIMULATION) AND (NOT REAL_ROBOT)))
    message(FATAL_ERROR "[CMake ERROR] The SIMULATION and REAL_ROBOT can only be one ON one OFF")
endif()

if(SIMULATION OR MOVE_BASE)
    add_definitions(-DCOMPILE_WITH_SIMULATION)
endif()

if(REAL_ROBOT)
    add_definitions(-DCOMPILE_WITH_REAL_ROBOT)
endif()
find_package(Boost)

# if(MOVE_BASE)
#     add_definitions(-DCOMPILE_WITH_MOVE_BASE)
# endif()

if(DEBUG)
    add_definitions(-DCOMPILE_DEBUG)
    find_package(Python3 COMPONENTS Development REQUIRED)
endif()


if(SIMULATION)
    add_definitions(-DCOMPILE_WITH_SIMULATION)
    find_package(catkin REQUIRED COMPONENTS
        controller_manager
        joint_state_controller
        gazebo_ros
        # gazebo
    )
endif()

find_package(catkin REQUIRED COMPONENTS
    genmsg
    robot_state_publisher
    roscpp
    std_msgs
    tf
    geometry_msgs
    bengine_legged_msgs
)
catkin_package(
 INCLUDE_DIRS include
#  LIBRARIES bengine_guide
 CATKIN_DEPENDS roscpp std_msgs
 bengine_legged_msgs
#  DEPENDS system_lib
)

include_directories(
    include
    ${Boost_INCLUDE_DIRS}
    ${catkin_INCLUDE_DIRS}
    ${GAZEBO_INCLUDE_DIRS}
)
include_directories(${Python3_INCLUDE_DIRS})

set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${GAZEBO_CXX_FLAGS} -O3")

# link_directories(
#     ${GAZEBO_LIBRARY_DIRS}
# )


###########
## Build ##
###########

# set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${GAZEBO_CXX_FLAGS} -O3")


file(GLOB_RECURSE SRC_LIST
    "src/*/*.cpp"
    "src/*/*.cc"
)

add_executable(junior_ctrl src/main.cpp ${SRC_LIST})

add_dependencies(junior_ctrl ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

target_link_libraries(junior_ctrl ${Python3_LIBRARIES}  ${catkin_LIBRARIES})

