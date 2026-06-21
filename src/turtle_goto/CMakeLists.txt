cmake_minimum_required(VERSION 3.10)
project(turtle_goto)

# Use C++17 (the ROS 2 standard)
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

# Find the build tool and each library we declared in package.xml
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(turtlesim REQUIRED)

# Compile our source file into an executable named "go_to_goal"
add_executable(go_to_goal src/go_to_goal.cpp)

# Tell the executable which ROS libraries it links against
ament_target_dependencies(go_to_goal rclcpp geometry_msgs turtlesim)

# Install the binary into the package's lib dir so `ros2 run` can find it
install(TARGETS go_to_goal
  DESTINATION lib/${PROJECT_NAME})

ament_package()
