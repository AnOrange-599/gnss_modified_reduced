#pragma once
#include <fstream>
#include <string>
#include <gnss_constant.hpp>

#include <gnss_modified/GnssMeasMsg.h>
using namespace std;
namespace gnss_modified{
    struct IMUIterator {
        ifstream file; //记录读取位置的文件指针
        double t, ax, ay, az, wx, wy, wz;//7个参数
        bool valid = false;//默认为false，标记为数据无效，防止未初始化就被使用。
    };
    struct ImageIterator {
        std::ifstream csv_file;      // 读 header.csv（跳过标题行）的指针
        cv::VideoCapture video_cap;  // 读 video.mp4
        double t;                   //当前帧对应的时间
        std::string frame_id;
        uint32_t width, height;
        std::string encoding;
        cv::Mat current_frame; //当前视频帧
        bool valid = false;
    };

    struct GNSSIterator {
        ifstream rinex_file;
        double t; // 统一存储一个时间戳，Obs类里的时间是gtime_t类型
        // shared_ptr<Obs> ObsPtr; //不知道直接把一个指针放进来行不行，注意这是一行数据
        // vector<gnss_modified::ObsPtr> rinex_meas;
        vector<ObsPtr> rinex_meas; // 这是一个历元的观测值列表
        bool valid = false;
    };
    struct EphemIterator
    {
        // ifstream rinex_file;
        double t; // 这里是bag播放时间，而不是星历的参考时间戳，也不是卫星发送电文的时间戳。
        // uint32_t sat;//卫星编号
        bool is_glo=false; // 直接使用一个标记判断是不是GLONASS，简化处理
        EphemPtr ephem; // 一条消息应该是仅仅包含一个卫星的星历
        GloEphemPtr glo_ephem; //如果上面是true，则启用这个

        // //是否已经添加过，默认是还没有添加过
        // bool is_exist=false;
        // double former_t;//上一次添加时的时间戳，也就是需要同时给t和former_t赋值
        //不对，这里还是有问题，因为使用过之后就会销毁的呀？
    };
    
}