cmake_minimum_required(VERSION 3.5)
project(dyros_fr3_controllers)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
    set(CMAKE_CXX_STANDARD 17)
    set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake                REQUIRED)
find_package(ament_index_cpp            REQUIRED)
find_package(controller_interface       REQUIRED)
find_package(franka_msgs                REQUIRED)
find_package(franka_semantic_components REQUIRED)
find_package(hardware_interface         REQUIRED)
find_package(moveit_core                REQUIRED)
find_package(moveit_msgs                REQUIRED)
find_package(pinocchio                  REQUIRED)
find_package(pluginlib                  REQUIRED)
find_package(rclcpp                     REQUIRED)
find_package(rclcpp_lifecycle           REQUIRED)
find_package(std_srvs                   REQUIRED)
find_package(std_msgs                   REQUIRED)
find_package(Eigen3                     REQUIRED)
find_package(dyros_robot_controller     REQUIRED)

add_library(${PROJECT_NAME} SHARED
        src/default_controller.cpp
        src/test_position_controller.cpp
        src/test_velocity_controller.cpp
        src/test_effort_controller.cpp
        src/test_dyros_robot_controller.cpp
        ../../dyros_robot_controller/examples/C++/src/fr3_controller.cpp
        src/twin_controller.cpp)

target_include_directories(${PROJECT_NAME} PUBLIC
        include
        ${EIGEN3_INCLUDE_DIRS}
        ../../dyros_robot_controller/examples/C++/include
)
        
ament_target_dependencies(${PROJECT_NAME}
        controller_interface
        franka_msgs
        franka_semantic_components
        hardware_interface
        moveit_core
        moveit_msgs
        pinocchio
        pluginlib
        rclcpp
        rclcpp_lifecycle
        std_srvs
        std_msgs
        dyros_robot_controller
)

pluginlib_export_plugin_description_file(controller_interface dyros_fr3_controllers_plugin.xml)

set(DYROS_ROBOTS_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../dyros_robot_controller/examples/robots")
get_filename_component(DYROS_ROBOTS_DIR "${DYROS_ROBOTS_DIR}" ABSOLUTE)
target_compile_definitions(${PROJECT_NAME} PRIVATE
        ROBOTS_DIRECTORY=\"${DYROS_ROBOTS_DIR}\"
)

install(TARGETS ${PROJECT_NAME}
        RUNTIME DESTINATION bin
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib
)

install(DIRECTORY include/
        DESTINATION include
)

install(DIRECTORY config launch
        DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY utils/
        DESTINATION lib/${PROJECT_NAME}/utils
        FILES_MATCHING PATTERN "*.py"
)

ament_export_include_directories(include)

ament_export_libraries(${PROJECT_NAME}
)

ament_export_dependencies(
        controller_interface
        pluginlib
        rclcpp
        rclcpp_lifecycle
        hardware_interface
        moveit_core
        dyros_robot_controller
)

ament_package()
