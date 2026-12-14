cmake_minimum_required(VERSION 3.8)
project(husky_ur_control)

# compilazione ottimizzata (-O3) se non si indica un altro tipo: colcon build --cmake-args -DCMAKE_BUILD_TYPE=Debug
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

# dipendenze
find_package(ament_cmake REQUIRED)
find_package(orocos_kdl REQUIRED)
find_package(urdf REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_kdl REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(husky_ur_interfaces REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_geometry REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters search segmentation features sample_consensus)

# togliere il commento alla sezione seguente per aggiungere
# a mano altre dipendenze.
# find_package(<dependency> REQUIRED)
add_executable(arm_control_node src/arm_control_node.cpp src/kdl_robot.cpp src/kdl_planner.cpp src/kdl_control.cpp)
target_include_directories(arm_control_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${EIGEN3_INCLUDE_DIRS})
target_compile_features(arm_control_node PUBLIC c_std_99 cxx_std_17)  # richiede C99 e C++17

ament_target_dependencies(arm_control_node 
  orocos_kdl
  rclcpp
  rclcpp_action
  kdl_parser
  sensor_msgs
  std_msgs
  geometry_msgs
  husky_ur_interfaces)

# passi di presa dalla posa del muro (marker ArUco o immagine di profondità)
add_executable(wall_grasp_node src/wall_grasp_node.cpp)
target_compile_features(wall_grasp_node PUBLIC c_std_99 cxx_std_17)
ament_target_dependencies(wall_grasp_node
  rclcpp
  rclcpp_action
  geometry_msgs
  std_msgs
  orocos_kdl
  tf2
  tf2_ros
  tf2_kdl
  husky_ur_interfaces)

# rilevamento del muro senza marker dall'immagine di profondità, con PCL
add_executable(wall_detector_node src/wall_detector_node.cpp)
target_compile_features(wall_detector_node PUBLIC c_std_99 cxx_std_17)
target_include_directories(wall_detector_node PUBLIC ${PCL_INCLUDE_DIRS})
target_link_libraries(wall_detector_node ${PCL_LIBRARIES})
ament_target_dependencies(wall_detector_node
  rclcpp
  sensor_msgs
  geometry_msgs
  cv_bridge
  image_geometry
  tf2
  tf2_ros
  tf2_eigen
  pcl_conversions)

install(TARGETS arm_control_node wall_grasp_node wall_detector_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)


if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # la riga seguente salta il linter che controlla il copyright;
  # commentarla quando tutti i sorgenti avranno copyright e licenza
  set(ament_cmake_copyright_FOUND TRUE)
  # la riga seguente salta cpplint (funziona solo in un repository git);
  # commentarla quando il pacchetto sarà in un repository git e
  # tutti i sorgenti avranno copyright e licenza
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
