#include <rosbag/bag.h>
#include <rosbag/view.h>
#include <rinex_helper.hpp>
#include <gnss_ros.hpp>
#include <ros/time.h> // 时间范围过滤，先处理前30秒的数据
#include <gnss_constant.hpp>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/Image.h>
#include <packer.hpp>

#define OUTPUT_BAG_FILEPATH "/root/GNSSModified_ws/src/gnss_modified/output/result.bag"
#define INPUT_FILEPATH "/root/GNSSModified_ws/src/gnss_modified/output"
#define OUTPUT_LOG_FILEPATH "/root/GNSSModified_ws/src/gnss_modified/output/rosplay.log"

using namespace gnss_modified;

int main(int argc, char **argv)
{
    google::InitGoogleLogging(OUTPUT_LOG_FILEPATH); // 初始化glog
    raw2bag(INPUT_FILEPATH, OUTPUT_BAG_FILEPATH);
    std::cout<<"result.bag has been packaged successfully\n";
    std::system("rosbag info /root/GNSSModified_ws/src/gnss_modified/output/result.bag");
    //应该记录下播放的结果，中间播发了哪些消息，可以查看自己有没有写对。
    // std::system("rosbag play /root/GNSSModified_ws/src/gnss_modified/output/result.bag --clock");
    google::ShutdownGoogleLogging(); // 程序结束时关闭
    return 0;
}