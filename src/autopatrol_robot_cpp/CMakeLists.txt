cmake_minimum_required(VERSION 3.8)
project(autopatrol_robot_cpp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)  #查找share下的包并拼接路径
find_package(rclcpp REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(geometry_msgs REQUIRED)    #查找几何消息包，提供 PoseStamped、Twist、Quaternion 等基础几何类型。
find_package(tf2_ros REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)         #自定义的yaml文件，需要链接yaml-cpp库(CMake的包名)
find_package(autopatrol_interfaces REQUIRED)  #查找你自己的自定义接口包
find_package(OpenCV REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(nav_msgs REQUIRED)



add_executable(multi_nav_client src/multi_nav_client.cpp)
add_executable(speakerServer src/speakerServer.cpp)
add_executable(path_recorder_pub src/path_recorder_pub.cpp)

ament_target_dependencies(multi_nav_client rclcpp tf2_ros autopatrol_interfaces 
 rclcpp_action nav2_msgs geometry_msgs tf2 tf2_geometry_msgs ament_index_cpp sensor_msgs)
ament_target_dependencies(speakerServer rclcpp autopatrol_interfaces)
ament_target_dependencies(path_recorder_pub rclcpp tf2_ros nav_msgs
 nav2_msgs geometry_msgs tf2 tf2_geometry_msgs ament_index_cpp)

#链接非ROS2的第三方库
target_link_libraries(multi_nav_client yaml-cpp)
target_link_libraries(multi_nav_client ${tf2_LIBRARIES})
target_link_libraries(speakerServer espeak-ng)
target_link_libraries(multi_nav_client cv_bridge::cv_bridge
  ${OpenCV_LIBS}
)

#安装可执行程序
install(TARGETS
  multi_nav_client speakerServer path_recorder_pub
  DESTINATION lib/${PROJECT_NAME}
)
#安装配置文件夹
install(DIRECTORY
  config
  DESTINATION share/${PROJECT_NAME}
)
#安装启动文件夹
install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
