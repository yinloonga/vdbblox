# A CMakeLists.txt for the vdbblox_ros package. The repository ignores *.txt (.gitignore), so it has no
# CMakeLists.txt; this one is written from the includes, the package.xml, the launch file (node type
# "vdbblox_ros_node") and 3rdparty/*.cmake. The authors' own file would be better.
# The Dockerfile copies it to vdbblox_ros/CMakeLists.txt inside the image only. To use it without Docker:
#   cp docker/vdbblox_ros.cmake vdbblox_ros/CMakeLists.txt
#   catkin config -DCMAKE_BUILD_TYPE=Release -DTHIRDPARTY_DIR=<folder with libigl, sophus and libmorton>
#   catkin build vdbblox_ros        # not MARSIM/, which has no CMakeLists.txt files either
# (the clone commands of the three header-only libraries, and the builds of oneTBB and OpenVDB, are in the Dockerfile).
cmake_minimum_required(VERSION 3.10)
project(vdbblox_ros LANGUAGES C CXX)
if(NOT THIRDPARTY_DIR)
  message(FATAL_ERROR "Set THIRDPARTY_DIR to the folder that holds libigl, sophus and libmorton")
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(catkin REQUIRED COMPONENTS
  message_generation roscpp rospy std_msgs sensor_msgs geometry_msgs nav_msgs visualization_msgs
  tf tf_conversions tf2_ros tf2_sensor_msgs pcl_conversions rosbag)
find_package(PCL REQUIRED COMPONENTS common filters features search kdtree)
find_package(Eigen3 REQUIRED)
find_package(OpenMP REQUIRED)
find_package(TBB CONFIG REQUIRED)
list(APPEND CMAKE_MODULE_PATH /usr/local/lib/cmake/OpenVDB)
find_package(OpenVDB REQUIRED COMPONENTS openvdb)

add_service_files(DIRECTORY srv FILES save_vdb_volume.srv)
generate_messages(DEPENDENCIES std_msgs)
catkin_package(INCLUDE_DIRS include CATKIN_DEPENDS message_runtime roscpp)

set(COMMON_SRC src/VDBbloxNode.cpp src/core/ESDFMap.cpp src/core/Transform.cpp src/core/transform.cpp
  src/tools/Timing.cc src/tools/Visualization.cpp)
add_library(vdbblox_core ${COMMON_SRC} src/core/TSDFMap.cpp src/tools/MarchingCubes.cpp)
set(CORE_LIBS vdbblox_core)
if(PATCHED_DIR)  # the same library with docker/patches/fixes.patch, from a patched copy of the package
  add_library(vdbblox_core_fixed ${COMMON_SRC} ${PATCHED_DIR}/src/core/TSDFMap.cpp ${PATCHED_DIR}/src/tools/MarchingCubes.cpp)
  list(APPEND CORE_LIBS vdbblox_core_fixed)
endif()
foreach(lib ${CORE_LIBS})
  add_dependencies(${lib} ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
  # Header-only libraries (libigl 2.3.0, Sophus 1.22.10, libmorton) are unpacked in THIRDPARTY_DIR.
  target_include_directories(${lib} PUBLIC include
    ${THIRDPARTY_DIR}/libigl/include ${THIRDPARTY_DIR}/sophus ${THIRDPARTY_DIR}/libmorton/include)
  target_include_directories(${lib} SYSTEM PUBLIC
    ${catkin_INCLUDE_DIRS} ${PCL_INCLUDE_DIRS} ${EIGEN3_INCLUDE_DIR})
  target_compile_definitions(${lib} PUBLIC SOPHUS_USE_BASIC_LOGGING=1)
  target_link_libraries(${lib} PUBLIC OpenVDB::openvdb TBB::tbb OpenMP::OpenMP_CXX
    ${catkin_LIBRARIES} ${PCL_LIBRARIES} glog gflags)
endforeach()

add_executable(vdbblox_ros_node app/run.cpp)
target_link_libraries(vdbblox_ros_node vdbblox_core)

# Replication node (docker/vdbblox_eval.cpp), only when EVAL_SRC is given: the same node, plus a dump of
# both grids and both meshes at shutdown.
if(EVAL_SRC)
  add_executable(vdbblox_eval ${EVAL_SRC})
  target_link_libraries(vdbblox_eval vdbblox_core)
  if(PATCHED_DIR)
    add_executable(vdbblox_eval_fixed ${EVAL_SRC})
    target_link_libraries(vdbblox_eval_fixed vdbblox_core_fixed)
  endif()
endif()
