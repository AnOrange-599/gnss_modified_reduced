//2026年2月10日用来将原始数据打包成bag文件

#ifndef GNSS_PACKER_HPP_
#define GNSS_PACKER_HPP_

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
#include <Iterator.hpp>

#include <gnss_modified/GnssMeasMsg.h>
#include <rinex_helper.hpp>

namespace gnss_modified{
    // std::map<uint8_t, std::vector<std::string>> sys2type;

    void raw2bag(const std::string &input_filepath, const std::string &output_filepath);

    void addSatEphem(std::vector<gnss_modified::EphemBasePtr> &ephems_of_this_sat, gnss_modified::GNSSIterator &obs_it, gnss_modified::ObsPtr &obs, rosbag::Bag &bag);

    void updateSatEphem(gnss_modified::ObsPtr &obs, std::vector<gnss_modified::EphemBasePtr> &ephems_of_this_sat, gnss_modified::GNSSIterator &obs_it, rosbag::Bag &bag);

    //IMU相关函数
    void init_imu_iterator(IMUIterator& it, const std::string& path);
    void read_next_imu(IMUIterator& it);
    sensor_msgs::Imu imu2msg(const IMUIterator& it);
    //图像相关函数
    void init_image_iterator(ImageIterator& it, const std::string& csv_path, 
        const std::string& video_path);
    void read_next_image(ImageIterator& it);
    sensor_msgs::Image image2msg(const ImageIterator& it);
    //GNSS观测值相关函数
    void init_obs_iterator(GNSSIterator& it, const std::string& path);
    //与前两个函数的区别在于，之前一次仅仅读取一行。这里是一次读取一个数据块。
    void read_next_obs(GNSSIterator& it);
    GnssMeasMsg obs2msg(const GNSSIterator& it);
    //GNSS星历相关
    //直接读取整个星历文件，建立起索引
    void init_ephem_iterator(const std::string path);
    bool ephem_filter(const vector<EphemBasePtr>& ephem, double last_t,double obs_t, EphemBasePtr& result_ephem, double& result_t);
    GnssEphemMsg ephem_it2msg(const EphemIterator& it);//将单卫星/单时间的数据插入文件
    GnssGloEphemMsg glo_ephem_it2msg(const EphemIterator& it);

}
#endif