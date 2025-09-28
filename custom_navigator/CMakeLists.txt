cmake_minimum_required(VERSION 3.8)
project(custom_navigator)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(tf2 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

set(HEADER_DIR "include/custom_navigator")
set(SRC_FILES 
	${HEADER_DIR}/CustomNavigator.hpp 
	src/CustomNavigator.cpp
)

set(FOLLOWER_DIR "src/follower")
set(FOLLOWER_SRC_FILES 
	${HEADER_DIR}/follower.hpp 
	${FOLLOWER_DIR}/follower.cpp 
	${FOLLOWER_DIR}/fol_ajust.cpp 
	${FOLLOWER_DIR}/fol_backward.cpp 
	${FOLLOWER_DIR}/fol_following.cpp 
	${FOLLOWER_DIR}/fol_front.cpp 
	${FOLLOWER_DIR}/fol_quarterTurn.cpp
	${FOLLOWER_DIR}/fol_speedChange.cpp
	${FOLLOWER_DIR}/scenario.cpp
)

set(XML_DIR "include/rapidXML")
set(XML_SRC_FILES 
	${XML_DIR}/rapidxml.hpp 
	${XML_DIR}/rapidxml_utils.hpp
)

# test_with_robot
add_executable(test_with_robot src/test_with_robot.cpp ${SRC_FILES})
target_include_directories(test_with_robot PUBLIC ${HEADER_DIR})
ament_target_dependencies(test_with_robot tf2 geometry_msgs rclcpp tf2_geometry_msgs)

# recorder
add_executable(recorder src/recorder.cpp ${SRC_FILES} ${HEADER_DIR}/recorder.hpp)
target_include_directories(recorder PUBLIC ${HEADER_DIR})
ament_target_dependencies(recorder tf2 geometry_msgs rclcpp tf2_geometry_msgs)

# experiment_identif
add_executable(experiment_identif src/experiment_identif.cpp ${SRC_FILES})
target_include_directories(experiment_identif PUBLIC ${HEADER_DIR})
ament_target_dependencies(experiment_identif tf2 geometry_msgs rclcpp tf2_geometry_msgs)

# experiment_radius
add_executable(experiment_radius src/experiment_radius.cpp ${SRC_FILES})
target_include_directories(experiment_radius PUBLIC ${HEADER_DIR})
ament_target_dependencies(experiment_radius tf2 geometry_msgs rclcpp tf2_geometry_msgs)

# follower
add_executable(follower ${FOLLOWER_SRC_FILES} ${SRC_FILES} ${XML_SRC_FILES})
target_include_directories(follower PUBLIC ${HEADER_DIR} ${XML_DIR})
ament_target_dependencies(follower tf2 geometry_msgs rclcpp tf2_geometry_msgs)

# simulator
add_executable(simulator src/simule.cpp ${SRC_FILES} ${HEADER_DIR}/simule.hpp)
target_include_directories(simulator PUBLIC ${HEADER_DIR})
ament_target_dependencies(simulator tf2 geometry_msgs rclcpp tf2_geometry_msgs)

install(TARGETS
  test_with_robot recorder experiment_identif experiment_radius follower simulator
  DESTINATION lib/${PROJECT_NAME}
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
