cmake_minimum_required(VERSION 3.8)
project(direct_sonar_odometry)

## Compile as C++17, supported in ROS Kinetic and newer
set(CMAKE_CXX_STANDARD 17)
SET(ROS_BUILD_TYPE RelWithDebInfo)
SET(CMAKE_BUILD_TYPE RelWithDebInfo)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -fopenmp")

## Find ament and ROS 2 packages
find_package(ament_cmake REQUIRED)
# Some VTK 9 packages (pulled in by PCL via pcl_conversions) link VTK::jsoncpp against
# JsonCpp::JsonCpp without defining it; load jsoncpp's own config first so the target exists.
find_package(jsoncpp CONFIG QUIET)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(image_transport REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
set(ROS_LIBS
  rclcpp::rclcpp
  image_transport::image_transport
  message_filters::message_filters
  cv_bridge::cv_bridge
  tf2_ros::tf2_ros
  pcl_conversions::pcl_conversions
  ${geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${std_srvs_TARGETS}
  ${visualization_msgs_TARGETS}
)
#set(Eigen3_DIR ${PROJECT_SOURCE_DIR}/Thirdparty/eigen3.3.4)
find_package(Eigen3 3.3 REQUIRED)
#set(OpenCV_DIR /home/da/project/Thirdparty/opencv3.2/share/OpenCV)
find_package(OpenCV REQUIRED)
find_package(PCL REQUIRED)
find_package(fmt REQUIRED)
find_package(g2o REQUIRED)
## System dependencies are found with CMake's conventions
# find_package(Boost REQUIRED COMPONENTS system)


## Uncomment this if the package has a setup.py. This macro ensures
## modules and global scripts declared therein get installed
## See http://ros.org/doc/api/catkin/html/user_guide/setup_dot_py.html
# catkin_python_setup()

################################################
## Declare ROS messages, services and actions ##
################################################

## To declare and build messages, services or actions from within this
## package, follow these steps:
## * Let MSG_DEP_SET be the set of packages whose message types you use in
##   your messages/services/actions (e.g. std_msgs, actionlib_msgs, ...).
## * In the file package.xml:
##   * add a build_depend tag for "message_generation"
##   * add a build_depend and a exec_depend tag for each package in MSG_DEP_SET
##   * If MSG_DEP_SET isn't empty the following dependency has been pulled in
##     but can be declared for certainty nonetheless:
##     * add a exec_depend tag for "message_runtime"
## * In this file (CMakeLists.txt):
##   * add "message_generation" and every package in MSG_DEP_SET to
##     find_package(catkin REQUIRED COMPONENTS ...)
##   * add "message_runtime" and every package in MSG_DEP_SET to
##     catkin_package(CATKIN_DEPENDS ...)
##   * uncomment the add_*_files sections below as needed
##     and list every .msg/.srv/.action file to be processed
##   * uncomment the generate_messages entry below
##   * add every package in MSG_DEP_SET to generate_messages(DEPENDENCIES ...)

## Generate messages in the 'msg' folder
# add_message_files(
#   FILES
#   Message1.msg
#   Message2.msg
# )

## Generate services in the 'srv' folder
# add_service_files(
#   FILES
#   Service1.srv
#   Service2.srv
# )

## Generate actions in the 'action' folder
# add_action_files(
#   FILES
#   Action1.action
#   Action2.action
# )

## Generate added messages and services with any dependencies listed here
# generate_messages(
#   DEPENDENCIES
#   geometry_msgs#   nav_msgs#   sensor_msgs#   std_msgs
# )

################################################
## Declare ROS dynamic reconfigure parameters ##
################################################

## To declare and build dynamic reconfigure parameters within this
## package, follow these steps:
## * In the file package.xml:
##   * add a build_depend and a exec_depend tag for "dynamic_reconfigure"
## * In this file (CMakeLists.txt):
##   * add "dynamic_reconfigure" to
##     find_package(catkin REQUIRED COMPONENTS ...)
##   * uncomment the "generate_dynamic_reconfigure_options" section below
##     and list every .cfg file to be processed

## Generate dynamic reconfigure parameters in the 'cfg' folder
# generate_dynamic_reconfigure_options(
#   cfg/DynReconf1.cfg
#   cfg/DynReconf2.cfg
# )

###########
## Build ##
###########

## Specify additional locations of header files
## Your package locations should be listed before other locations
include_directories(
# include
        ${PCL_INCLUDE_DIRS}
        /home/da/project/ros/direct_sonar_ws/src/direct_sonar_odometry/Thirdparty/eigen3.3.4/include/eigen3
)
link_directories(
        ${PCL_LIBRARY_DIRS})
add_definitions(${PCL_DEFINITIONS})
set(G2O_LIBS g2o::core g2o::types_sba g2o::types_slam3d g2o::opengl_helper g2o::solver_csparse g2o::stuff g2o::csparse_extension)


## Declare a C++ library
# add_library(${PROJECT_NAME}
#   src/${PROJECT_NAME}/direct_sonar_odometry.cpp
# )

## Add cmake target dependencies of the library
## as an example, code may need to be generated before libraries
## either from message generation or dynamic reconfigure
# add_dependencies(${PROJECT_NAME} ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

## Declare a C++ executable
## With catkin_make all packages are built within a single CMake context
## The recommended prefix ensures that target names across packages don't collide
# add_executable(${PROJECT_NAME}_node src/direct_sonar_odometry_node.cpp)
#add_executable(direct_sonar_odometry_node src/cv_bridge.cpp src/rgb_colors.cpp src/direct_semidense_ros.cpp
#        )
#target_link_libraries(direct_sonar_odometry_node ${catkin_LIBRARIES} ${OpenCV_LIBS} ${G2O_LIBS})

add_library(direct_sonar_odometry_lib
        src/System.cpp
        src/System.h
        src/Frame.cpp
        src/Frame.h
        src/MapPoint.cpp
        src/MapPoint.h
        src/Track.cpp
        src/Track.h
        src/OptimizationType.cpp
        src/OptimizationType.h
        src/nanoflann.hpp
        src/LocalMapping.cpp
        src/LocalMapping.h
        src/FlowMotionEstimator.cpp
        src/FlowMotionEstimator.h)
target_link_libraries(direct_sonar_odometry_lib ${ROS_LIBS} ${PCL_LIBRARIES} ${OpenCV_LIBS} ${G2O_LIBS} fmt::fmt-header-only)

add_executable(aracati2017_node src/run_aracati2017.cpp)
target_link_libraries(aracati2017_node direct_sonar_odometry_lib)

#add_executable(sim_node src/run_sim.cpp)
#target_link_libraries(sim_node direct_sonar_odometry_lib)


add_executable(traj_align src/traj_se3_align.cpp)
target_link_libraries(traj_align ${ROS_LIBS} ${OpenCV_LIBS} ${G2O_LIBS} fmt::fmt-header-only)

add_executable(repub_gt src/RepubGT.cpp)
target_link_libraries(repub_gt ${ROS_LIBS})

#add_executable(direct_sonar_odometry_test src/direct_semidense.cpp)
#target_link_libraries(direct_sonar_odometry_test ${catkin_LIBRARIES} ${OpenCV_LIBS} ${G2O_LIBS})
#
#add_executable(pyramid_test src/pyramid_test.cpp src/nanoflann.hpp)
#target_link_libraries(pyramid_test ${catkin_LIBRARIES} ${OpenCV_LIBS} ${G2O_LIBS})

## Rename C++ executable without prefix
## The above recommended prefix causes long target names, the following renames the
## target back to the shorter version for ease of user use
## e.g. "rosrun someones_pkg node" instead of "rosrun someones_pkg someones_pkg_node"
# set_target_properties(${PROJECT_NAME}_node PROPERTIES OUTPUT_NAME node PREFIX "")

## Add cmake target dependencies of the executable
## same as for the library above
# add_dependencies(${PROJECT_NAME}_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

## Specify libraries to link a library or executable target against
# target_link_libraries(${PROJECT_NAME}_node
#   ${catkin_LIBRARIES}
# )

#############
## Install ##
#############

# all install targets should use catkin DESTINATION variables
# See http://ros.org/doc/api/catkin/html/adv_user_guide/variables.html

## Mark executable scripts (Python etc.) for installation
## in contrast to setup.py, you can choose the destination
# catkin_install_python(PROGRAMS
#   scripts/my_python_script
#   DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
# )

## Mark executables for installation
install(TARGETS direct_sonar_odometry_lib aracati2017_node traj_align repub_gt
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

## Mark libraries for installation
## See http://docs.ros.org/melodic/api/catkin/html/howto/format1/building_libraries.html
# install(TARGETS ${PROJECT_NAME}
#   ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
#   LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
#   RUNTIME DESTINATION ${CATKIN_GLOBAL_BIN_DESTINATION}
# )

## Mark cpp header files for installation
# install(DIRECTORY include/${PROJECT_NAME}/
#   DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
#   FILES_MATCHING PATTERN "*.h"
#   PATTERN ".svn" EXCLUDE
# )

## Mark other files for installation (e.g. launch and bag files, etc.)
install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

#############
## Testing ##
#############

## Add gtest based cpp test target and link libraries
# catkin_add_gtest(${PROJECT_NAME}-test test/test_direct_sonar_odometry.cpp)
# if(TARGET ${PROJECT_NAME}-test)
#   target_link_libraries(${PROJECT_NAME}-test ${PROJECT_NAME})
# endif()

## Add folders to be run by python nosetests
# catkin_add_nosetests(test)

ament_package()
