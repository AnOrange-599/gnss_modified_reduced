#include "extractor.hpp"

namespace gnss_modified{
    void imu2file(const std::string &imu_filepath, 
        const std::vector<sensor_msgs::ImuConstPtr> imus){
        FILE *fp = fopen(imu_filepath.c_str(), "w");
        //IMU数据有文件头吗？
        fprintf(fp, "t, ax, ay, ax, wx, wy, wz\n");
        // ---- Write data ----
        for(auto &m:imus){
            //首先需要把时间从double的秒转换到原始时间戳是吗？应该不用
            //用最简单的方法，一行就是一条数据，时间+3加速度+3角速度
            double t = m->header.stamp.toSec();
            double ax = m->linear_acceleration.x;
            double ay = m->linear_acceleration.y;
            double az = m->linear_acceleration.z;
            double wx = m->angular_velocity.x;
            double wy = m->angular_velocity.y;
            double wz = m->angular_velocity.z;
            fprintf(fp, "%.9f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\n", t, ax, ay, az, wx, wy, wz);
        }

        fclose(fp);
    }
    void img2pngs(const std::string &img_filepath,
        const sensor_msgs::ImageConstPtr img){
        cv_bridge::CvImageConstPtr cv_ptr = cv_bridge::toCvShare(img);
        cv::imwrite(img_filepath, cv_ptr->image);
    }
    void img2video(const std::string &bag_filepath, const std::string &output_filepath){
        //固定写法，前10秒的bag视图
        rosbag::Bag bag;
        bag.open(bag_filepath, rosbag::bagmode::Read);
        std::vector<std::string> topics;
        topics.push_back("/cam1/image_raw");//cam1是左相机！！
        rosbag::View view_all(bag);
        ros::Time start_time = view_all.getBeginTime();
        //2026年2月16日（除夕）改成提取30秒
        ros::Time end_time = start_time + ros::Duration(180.0);
        rosbag::View view(bag, rosbag::TopicQuery(topics), start_time, end_time);
        //新建一个文本文件，并创建指针
        FILE *fp = fopen((output_filepath+"/header.csv").c_str(), "w");
        fprintf(fp, "timestamp_sec,frame_id,width,height,encoding\n");
        //声明一个writer
        cv::VideoWriter writer;


        //开始提取
        for (const auto& m : view) {
            sensor_msgs::ImageConstPtr img_msg = m.instantiate<sensor_msgs::Image>();
            if (!img_msg) continue;

            //写入文本文件
            double timestamp = img_msg->header.stamp.toSec();//注意写->，不是.
            std::string frame_id = img_msg->header.frame_id;
            uint32_t width = img_msg->width;
            uint32_t height = img_msg->height;
            std::string encoding = img_msg->encoding;
            //其他的消息中的数据，在这里补上
            fprintf(fp, "%.9f,%s,%u,%u,%s\n",timestamp,frame_id.c_str(),width, height, encoding.c_str());

            // 转 OpenCV Mat
            cv::Mat img;
            img = cv_bridge::toCvCopy(img_msg, "mono8")->image; // 强制灰度
            
            // 为什么要!writer.isOpened()？保证只在第一次初始化，并执行writer.open
            if (!writer.isOpened()) {
                int fps = 20; // 可以设为固定值（不影响时间戳），实际上采样频率大概就是20帧
                std::string output_video_filepath=output_filepath+"/video.mp4";
                writer.open(output_video_filepath, cv::VideoWriter::fourcc('a','v','c','1'),
                            fps, img.size(), false); // false = grayscale，mp4v是Linux下常用的文件后缀
            }

            // 写入视频帧
            writer.write(img);
        }

        writer.release();
        bag.close();
        fclose(fp);
    }



}
