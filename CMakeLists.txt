cmake_minimum_required(VERSION 2.8.3)
project(gnss_modified)

# 核心：指定自定义FindGlog.cmake的路径（解决Glog找不到的关键）
set(CMAKE_MODULE_PATH ${PROJECT_SOURCE_DIR}/cmake)

# 编译模式+基础编译参数（仅保留必要的C++11和优化参数）
set(CMAKE_BUILD_TYPE "debug")
set(CMAKE_CXX_FLAGS "-std=c++11 -O3 -Wall -fPIC")

# 引入ROS组件（核心：添加rosbag解决rosbag::Bag未定义引用）
find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  message_generation
  rosbag  # 关键：引入rosbag组件，依赖链自动整合到${catkin_LIBRARIES}
  cv_bridge # 为了保存图像
)

# 加载自定义msg文件并生成消息代码
file(GLOB_RECURSE message_files ${PROJECT_SOURCE_DIR}/msg/*.msg)
add_message_files(FILES 
    GnssTimeMsg.msg
    GnssEphemMsg.msg
    GnssGloEphemMsg.msg
    GnssMeasMsg.msg
    GnssObsMsg.msg
    GnssBestXYZMsg.msg
    GnssPVTSolnMsg.msg
    GnssSvsMsg.msg
    GnssTimePulseInfoMsg.msg
    StampedFloat64Array.msg
)
generate_messages(DEPENDENCIES std_msgs)

# 声明ROS包依赖（仅保留必要的消息运行时依赖）
catkin_package(CATKIN_DEPENDS message_runtime)

# 引入第三方库（Eigen3+Glog）
find_package(Eigen3 REQUIRED)
find_package(Glog REQUIRED)
find_package(OpenCV REQUIRED)  # OpenCV

# 头文件包含目录
include_directories(
  ${EIGEN3_INCLUDE_DIR}
  ${GLOG_INCLUDE_DIR}
  ${catkin_INCLUDE_DIRS}
  ${PROJECT_SOURCE_DIR}/include/gnss_modified/
)

# 构建可执行文件
set(SRC_FILES
    # src/main_raw2bag.cpp
    # src/main_bag2raw.cpp
    src/main_spp.cpp
    src/extractor.cpp
    src/packer.cpp
    src/gnss_spp.cpp
    src/gnss_ros.cpp
    src/gnss_utility.cpp
    src/rinex_helper.cpp
)

add_executable(bag2rinex ${SRC_FILES})

# 链接依赖库（核心：${catkin_LIBRARIES}已包含rosbag+roscpp等所有ROS库）
target_link_libraries(bag2rinex
  ${catkin_LIBRARIES}
  ${GLOG_LIBRARIES}
  ${OpenCV_LIBS} 
)

# 确保消息生成完成后再编译可执行文件
add_dependencies(bag2rinex ${PROJECT_NAME}_generate_messages_cpp)
