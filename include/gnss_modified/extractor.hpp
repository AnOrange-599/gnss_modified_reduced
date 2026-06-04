//2026年2月9日开始写提取IMU和IMG数据的函数，使用与gnss_comm类似的风格C with class

#ifndef GNSS_EXTRACTOR_HPP_
#define GNSS_EXTRACTOR_HPP_

#include <rosbag/bag.h>
#include <rosbag/view.h>
#include <rinex_helper.hpp>
#include <gnss_ros.hpp>
#include <gnss_constant.hpp>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/Image.h>
//处理图片需要OpenCV库
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>

namespace gnss_modified{
    //将IMU消息写入文件，输入参数是输出路径和一个view，仅仅包含IMU话题的消息
    void imu2file(const std::string &imu_filepath, 
        const std::vector<sensor_msgs::ImuConstPtr> imus);
    //这里只能处理单个图像，立刻写入，防止内存爆炸
    void img2pngs(const std::string &img_filepath,
        const sensor_msgs::ImageConstPtr img);
    //注意这个路径最末是一个文件夹，下面会新建一个视频，和一个文本文件
    void img2video(const std::string &bag_filepath,
        const std::string &output_filepath);



}












#endif