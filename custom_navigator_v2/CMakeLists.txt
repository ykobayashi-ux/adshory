cmake_minimum_required(VERSION 3.8)
project(custom_navigator_v2)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(tf2 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

set(HEADER_DIR "include/custom_navigator_v2")
set(SRC_FILES 
	${HEADER_DIR}/conv_fun.hpp 
	src/conv_fun.cpp 
	${HEADER_DIR}/Localizer.hpp 
	src/Localizer.cpp
	${HEADER_DIR}/CustomNavigator.hpp 
	src/CustomNavigator.cpp
)

set(SIM_SRC_FILES 
	${HEADER_DIR}/conv_fun.hpp 
	src/conv_fun.cpp 
	${HEADER_DIR}/Localizer.hpp 
	src/Localizer_sim.cpp
	${HEADER_DIR}/CustomNavigator.hpp 
	src/CustomNavigator.cpp
)

set(FOLLOWER_SRC_FILES 
	${HEADER_DIR}/follower.hpp 
	src/scenario.cpp
)

set(XML_DIR "include/rapidXML")
set(XML_SRC_FILES 
	${XML_DIR}/rapidxml.hpp 
	${XML_DIR}/rapidxml_utils.hpp
)

set(NATNET_DIR "include/NatNet_SDK_4.0_ubuntu/include")
set(NATNET_SRC_FILES 
	${NATNET_DIR}/NatNetCAPI.h
	${NATNET_DIR}/NatNetClient.h
	${NATNET_DIR}/NatNetRepeater.h
	${NATNET_DIR}/NatNetRequests.h
	${NATNET_DIR}/NatNetTypes.h
)
set(NATNET_LIB_DIR "include/NatNet_SDK_4.0_ubuntu/lib")
link_directories(${PROJECT_SOURCE_DIR}/${NATNET_LIB_DIR})
set(ORIGIN $ORIGIN)
set(CMAKE_INSTALL_RPATH "${ORIGIN}")

# add_executable(test_natnet src/test_natnet.cpp ${NATNET_SRC_FILES})
# target_include_directories(test_natnet PUBLIC ${NATNET_DIR} ${NATNET_LIB_DIR})
# target_link_libraries(test_natnet libNatNet.so)

# test_with_robot
# add_executable(test_with_robot src/test_with_robot.cpp ${SRC_FILES})
# target_include_directories(test_with_robot PUBLIC ${HEADER_DIR})
# ament_target_dependencies(test_with_robot tf2 geometry_msgs rclcpp tf2_geometry_msgs)

# recorder
# add_executable(recorder src/recorder.cpp ${SRC_FILES} ${HEADER_DIR}/recorder.hpp)
# target_include_directories(recorder PUBLIC ${HEADER_DIR})
# ament_target_dependencies(recorder tf2 geometry_msgs rclcpp tf2_geometry_msgs)

# experiment_identif
# add_executable(experiment_identif src/experiment_identif.cpp ${SRC_FILES})
# target_include_directories(experiment_identif PUBLIC ${HEADER_DIR})
# ament_target_dependencies(experiment_identif tf2 geometry_msgs rclcpp tf2_geometry_msgs)

# experiment_radius
# add_executable(experiment_radius src/experiment_radius.cpp ${SRC_FILES})
# target_include_directories(experiment_radius PUBLIC ${HEADER_DIR})
# ament_target_dependencies(experiment_radius tf2 geometry_msgs rclcpp tf2_geometry_msgs)

# follower line
add_executable(follower_line src/follower_line.cpp ${FOLLOWER_SRC_FILES} ${SRC_FILES} ${XML_SRC_FILES} ${NATNET_SRC_FILES})
target_include_directories(follower_line PUBLIC ${HEADER_DIR} ${XML_DIR} ${NATNET_DIR})
target_link_libraries(follower_line libNatNet.so)
ament_target_dependencies(follower_line tf2 geometry_msgs rclcpp tf2_geometry_msgs)

# sim follower line
add_executable(sim_follower_line src/follower_line.cpp ${FOLLOWER_SRC_FILES} ${SIM_SRC_FILES} ${XML_SRC_FILES} ${NATNET_SRC_FILES})
target_include_directories(sim_follower_line PUBLIC ${HEADER_DIR} ${XML_DIR} ${NATNET_DIR})
target_link_libraries(sim_follower_line libNatNet.so)
ament_target_dependencies(sim_follower_line tf2 geometry_msgs rclcpp tf2_geometry_msgs)

# simulator (pos transmitted by ROS)
# add_executable(simulator src/simule.cpp ${SRC_FILES} ${HEADER_DIR}/simule.hpp)
# target_include_directories(simulator PUBLIC ${HEADER_DIR})
# ament_target_dependencies(simulator tf2 geometry_msgs rclcpp tf2_geometry_msgs)

# test_localizer
add_executable(test_localizer src/test_localizer.cpp 
	${HEADER_DIR}/Localizer.hpp src/Localizer.cpp 
	${HEADER_DIR}/conv_fun.hpp src/conv_fun.cpp 
	${NATNET_SRC_FILES})
target_include_directories(test_localizer PUBLIC ${HEADER_DIR} ${NATNET_DIR} ${NATNET_LIB_DIR})
target_link_libraries(test_localizer libNatNet.so)
ament_target_dependencies(test_localizer tf2 geometry_msgs rclcpp tf2_geometry_msgs)

install(TARGETS
#  test_with_robot recorder experiment_identif experiment_radius simulator 
  follower_line 
  sim_follower_line 
  test_localizer
  DESTINATION lib/${PROJECT_NAME}
)

install(FILES
  ${PROJECT_SOURCE_DIR}/${NATNET_LIB_DIR}/libNatNet.so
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
