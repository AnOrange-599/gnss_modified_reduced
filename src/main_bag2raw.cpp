#include <rosbag/bag.h>
#include <rosbag/view.h>
#include <rinex_helper.hpp>
#include <gnss_ros.hpp>
#include <ros/time.h> // 时间范围过滤，先处理前30秒的数据
#include <gnss_constant.hpp>
#include <gnss_utility.hpp>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/Image.h>
#include <extractor.hpp>


#define INPUT_BAG_FILEPATH "/root/gvins_ws/src/GVINS/GVINS-Dataset/sports_field.bag"
// #define INPUT_BAG_FILEPATH "/root/GNSSModified_ws/src/gnss_modified/output/result.bag"
#define OUTPUT_OBS_FILEPATH "/root/GNSSModified_ws/src/gnss_modified/output/rinex.obs"
#define OUTPUT_EPHEM_FILEPATH "/root/GNSSModified_ws/src/gnss_modified/output/rinex.ephem"

#define OUTPUT_IMU_FILEPATH "/root/GNSSModified_ws/src/gnss_modified/output/imu.csv"
//图像比较特殊，不能直接写入文件名，统一写入Image文件夹
#define OUTPUT_IMG_FILEPATH "/root/GNSSModified_ws/src/gnss_modified/output/Image"



using namespace std;
using namespace gnss_modified;

std::vector<std::vector<ObsPtr>> parse_gnss_meas(const std::string &bag_filepath)
{
    std::vector<std::vector<ObsPtr>> result;
    rosbag::Bag bag;
    bag.open(bag_filepath, rosbag::bagmode::Read);
    std::vector<std::string> topics;
    topics.push_back("/ublox_driver/range_meas");


    rosbag::View view_all(bag);  // 创建空View，覆盖整个bag
    ros::Time start_time = view_all.getBeginTime();  // View有getBeginTime()
    cout << "实际起始消息时间：" << view_all.getBeginTime().toSec() << "s" << endl;
    ros::Time end_time = start_time + ros::Duration(180.0); 
    // 核心修改2：View构造时添加时间范围过滤
    rosbag::View view(bag, rosbag::TopicQuery(topics), start_time, end_time);
    // rosbag::View view(bag, rosbag::TopicQuery(topics));
    // std::cout << "消息总数：" << view.size() << std::endl;
    for(rosbag::MessageInstance const m : view)
    {
        GnssMeasMsgConstPtr obs_msg = m.instantiate<GnssMeasMsg>();
        // fprintf(stdout,"The first obs_msg.header.stamp %.4f\n",m.getTime().toSec());
        // fprintf(stdout,"The time stamp of observation is %.4f\n",
        //     time2sec(gpst2utc(gpst2time(obs_msg->meas[0].time.week,obs_msg->meas[0].time.tow))));
        

        if (obs_msg == NULL)
            continue;
        std::vector<ObsPtr> obs = msg2meas(obs_msg);
        result.push_back(obs);
    }
    return result;
}
std::vector<EphemPtr> parse_ephem(const std::string &bag_filepath){
    std::vector<EphemPtr> result;
    rosbag::Bag bag;
    bag.open(bag_filepath, rosbag::bagmode::Read);
    std::vector<std::string> topics;
    topics.push_back("/ublox_driver/ephem");//设定需要提取的主题
    //提取前30秒
    rosbag::View view_all(bag);
    ros::Time start_time = view_all.getBeginTime();
    ros::Time end_time = start_time + ros::Duration(180.0); 
    rosbag::View view(bag, rosbag::TopicQuery(topics), start_time, end_time);
    std::cout << "星历消息（除了GLONASS）总数：" << view.size() << std::endl;
    //遍历每一条消息
    for(rosbag::MessageInstance const m : view){
        GnssEphemMsgConstPtr ephem_msg = m.instantiate<GnssEphemMsg>();
        EphemPtr ephem = msg2ephem(ephem_msg);
        result.push_back(ephem);
        //这一条消息打印出来
        // fprintf(stdout,"result.sat：%s\n",sat2str(ephem->sat));
        // std::cout<<"result.sat："<<sat2str(ephem->sat)<<std::endl;
        // fprintf(stdout,"The header.stamp in bag file is %.4f\n",m.getTime().toSec());
        // fprintf(stdout,"Time of Reception ttr：%.4f\n",time2sec(gpst2utc(ephem->ttr)));
        // fprintf(stdout,"toe：%.4f\n",time2sec(gpst2utc(ephem->toe)));
    }
    return result;
}
std::vector<sensor_msgs::ImuConstPtr> parse_imu(const std::string &bag_filepath){
    std::vector<sensor_msgs::ImuConstPtr> imus;
    rosbag::Bag bag;
    bag.open(bag_filepath, rosbag::bagmode::Read);
    std::vector<std::string> topics;
    topics.push_back("/imu0");
    rosbag::View view_all(bag);  // 创建空View，覆盖整个bag
    ros::Time start_time = view_all.getBeginTime();  // View有getBeginTime()
    cout << "IMU数据起始消息时间：" << view_all.getBeginTime().toSec() << "s" << endl;
    ros::Time end_time = start_time + ros::Duration(180.0); 
    rosbag::View view(bag, rosbag::TopicQuery(topics), start_time, end_time);
    for (const auto& m : view) {
        imus.push_back(m.instantiate<sensor_msgs::Imu>());
    }
    bag.close();
    return imus;
}
void parse_img(const std::string &bag_filepath, const std::string &output_filepath){
    sensor_msgs::ImageConstPtr img;
    rosbag::Bag bag;
    bag.open(bag_filepath, rosbag::bagmode::Read);
    std::vector<std::string> topics;
    topics.push_back("/cam1/image_raw");//cam1是左相机！！
    rosbag::View view_all(bag);
    ros::Time start_time = view_all.getBeginTime();
    ros::Time end_time = start_time + ros::Duration(10.0); //提取10秒，这个不敢多了
    rosbag::View view(bag, rosbag::TopicQuery(topics), start_time, end_time);

    for (const auto& m : view) {
        img=m.instantiate<sensor_msgs::Image>();
        //需要拼接字符串，形成完整的文件名
        ros::Time t = img->header.stamp;
        std::string name = std::to_string(t.sec) + "_" + std::to_string(t.nsec) + ".png";
        std::string output_filename=output_filepath + '/' + name;
        img2pngs(output_filename, img);
    }
    bag.close();
}


int main(int argc, char **argv)
{
    //提取观测文件
    //首先将bag文件转换为变量，返回的是观测值列表
    std::vector<std::vector<ObsPtr>> all_gnss_meas = parse_gnss_meas(INPUT_BAG_FILEPATH);
    //将变量写入文件
    obs2rinex(OUTPUT_OBS_FILEPATH, all_gnss_meas);
    std::cout << "Observation abstract has done\n";

    // //继续提取星历文件，放弃从BAG文件提取星历了
    // std::vector<EphemPtr> ephems=parse_ephem(INPUT_BAG_FILEPATH);
    // ephem2rinex(OUTPUT_EPHEM_FILEPATH, ephems);


    // 提取IMU数据
    auto imus=parse_imu(INPUT_BAG_FILEPATH);
    imu2file(OUTPUT_IMU_FILEPATH, imus);
    std::cout<<"IMU data has been extracted successfully\n";


    //图像提取如何操作？
    // parse_img(INPUT_BAG_FILEPATH,OUTPUT_IMG_FILEPATH);
    img2video(INPUT_BAG_FILEPATH,OUTPUT_IMG_FILEPATH);
    std::cout<<"IMG data has been extracted successfully\n";

    return 0;
}