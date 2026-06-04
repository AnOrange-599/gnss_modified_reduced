#include "packer.hpp"
using namespace std;
namespace gnss_modified{
    //直接定义在cpp文件，而不是hpp文件
    //每个卫星对应的观测值列表，比如C1C，L1C等
    std::map<uint8_t, std::vector<std::string>> sys2type;
    //需要一个字典，存储每个卫星对应的星历数据
    map<uint32_t, vector<EphemBasePtr>> sat2ephem;
    // 字典，对应当前已经添加过星历的卫星们，里面还记录了最后一次添加的时间。
    map<uint32_t, EphemIterator> ephems;

    void raw2bag(const string &input_filepath, const string &output_filepath){
        string imu_path=input_filepath+"/imu.csv";
        string obs_path=input_filepath+"/rinex.obs";
        string nav_path=input_filepath+"/rinex.nav";
        string video_path=input_filepath+"/Image/video.mp4";
        string video_header_path=input_filepath+"/Image/header.csv";
        // cout<<imu_path<<'\n'<<video_path<<endl;//检查一下路径有没有拼接正确
        //接下来开始逐个进行处理
        rosbag::Bag bag;
        bag.open(output_filepath, rosbag::bagmode::Write);

        //定义几个Iterator，2026年2月10日写了imu和图像
        IMUIterator imu_it;
        init_imu_iterator(imu_it,imu_path);
        ImageIterator img1_it; //一定要记得cam1是左相机，这里只有左相机
        init_image_iterator(img1_it,video_header_path,video_path);
        GNSSIterator obs_it;
        init_obs_iterator(obs_it,obs_path);
        fprintf(stdout, "第一个时间戳对应的UTC时间为：%.4f\n", obs_it.t);
        //执行星历的初始化，读其整个文件
        init_ephem_iterator(nav_path);
        // //G02的星历输出一下（Debug）
        // for(auto m: sat2ephem[2]){
        //     printf("卫星%s(编号%d)，时间为：%.4f\n", sat2str(m->sat).c_str(), m->sat, time2sec(gpst2utc(m->toe)));
        // }


        //进入循环，只要有一个还存在有效数据，就继续循环。
        while (imu_it.valid || img1_it.valid ||obs_it.valid){
            //找出最小的那个时间，所有有效数据的最小时间
            double min_t=numeric_limits<double>::max();//先设置为无穷大
            if (imu_it.valid)  {
                min_t = std::min(min_t, imu_it.t);
                // fprintf(stdout, "IMU时间为%.4f\n", imu_it.t); // %.4f 保留4位小数
            }
            if (img1_it.valid) {
                min_t = std::min(min_t, img1_it.t);
                // fprintf(stdout, "图像时间为%.4f\n", img1_it.t);
            }
            if (obs_it.valid) {
                min_t = std::min(min_t, obs_it.t);
                // fprintf(stdout, "GNSS观测时间为%.4f\n", obs_it.t);
            }

            
            // 按优先级或时间顺序处理（时间相等时可都处理）
            if (imu_it.valid && imu_it.t == min_t) {
                bag.write("/imu0", ros::Time(imu_it.t), imu2msg(imu_it));
                printf("写入了一个IMU消息，时间戳为%.4f\n",ros::Time(imu_it.t).toSec());
                read_next_imu(imu_it);
            }
            if (img1_it.valid && img1_it.t == min_t) {
                bag.write("/cam1/image_raw", ros::Time(img1_it.t), image2msg(img1_it));
                read_next_image(img1_it);
            }
            if(obs_it.valid && obs_it.t == min_t){
                bag.write("/ublox_driver/range_meas", ros::Time(obs_it.t), obs2msg(obs_it));
                
                //存在GNSS观测值，那就需要检查星历
                for(auto obs: obs_it.rinex_meas){
                    //检查每一个观测值，当前观测值的卫星，检查是否在字典已经存在星历
                    vector<EphemBasePtr> ephems_of_this_sat =sat2ephem[obs->sat];//当前这颗卫星的星历数据列表

                    if (ephems.count(obs->sat)){//这个卫星已经加入过了
                        updateSatEphem(obs, ephems_of_this_sat, obs_it, bag);
                    }
                    else{
                        addSatEphem(ephems_of_this_sat, obs_it, obs, bag);
                    }
                    
                }

                read_next_obs(obs_it);
            }
        }
        bag.close();
    }

    //添加新的卫星星历，也就是之前没有添加过的情况
    void addSatEphem(std::vector<gnss_modified::EphemBasePtr> &ephems_of_this_sat, gnss_modified::GNSSIterator &obs_it, gnss_modified::ObsPtr &obs, rosbag::Bag &bag)
    {
        // 该卫星没被添加过，直接添加距离最近的已有星历，上一次记录的时间就是0
        double new_t;
        EphemBasePtr new_ephem;
        if (ephem_filter(ephems_of_this_sat, 0.0, obs_it.t, new_ephem, new_t))//如果存在比0.0更新的星历，也就是存在星历
        {
            // 在字典中加入对应的键值对
            EphemIterator ephem_it;
            ephem_it.t = new_t;
            if(satsys(obs->sat,nullptr)==SYS_GLO) {//如果是GLONASS
                ephem_it.is_glo=true;//标记为GLONASS
                ephem_it.glo_ephem=std::dynamic_pointer_cast<GloEphem>(new_ephem);//注意要转换成GLONASS的星历结构体
                ephems.emplace(obs->sat, ephem_it);
                bag.write("/ublox_driver/glo_ephem", ros::Time(obs_it.t), glo_ephem_it2msg(ephem_it));

            }
            else{ //其他的卫星系统
                ephem_it.ephem = std::dynamic_pointer_cast<Ephem>(new_ephem);
                ephems.emplace(obs->sat, ephem_it);
                // 经过上面的判断和处理，已经得到了最新的星历数据，接下来需要写入bag
                bag.write("/ublox_driver/ephem", ros::Time(obs_it.t), ephem_it2msg(ephem_it));
            }

            printf("写入新星历消息%s(卫星编号%d)，参考时间为：%.4f，bag播放时间为%.4f\n", sat2str(obs->sat).c_str(), obs->sat, ephem_it.t, obs_it.t);
        }
    }

    //更新卫星星历，并写入bag文件。这个是重构得到的函数，本来是之间写在if里面的
    void updateSatEphem(gnss_modified::ObsPtr &obs, std::vector<gnss_modified::EphemBasePtr> &ephems_of_this_sat, gnss_modified::GNSSIterator &obs_it, rosbag::Bag &bag)
    {
        // 定义新的星历数据块和新的时间戳
        double new_t;
        EphemBasePtr new_ephem;
        // 这颗卫星对应的iterator
        EphemIterator &ephem_it = ephems[obs->sat];
        // 已经存在该卫星，检查是否有更新的星历
        if (ephem_filter(ephems_of_this_sat, ephem_it.t, obs_it.t, new_ephem, new_t))//如果存在时间更新的星历
        {
            // 如果存在新星历，则更新
            // ephem_it.ephem = new_ephem;
            ephem_it.t = new_t;
            ////经过上面的判断和处理，已经得到了最新的星历数据，将更新后的数据写入bag
            if(satsys(obs->sat,nullptr)==SYS_GLO) {//如果是GLONASS
                ephem_it.is_glo=true;//标记为GLONASS
                ephem_it.glo_ephem=std::dynamic_pointer_cast<GloEphem>(new_ephem);//注意要转换成GLONASS的星历结构体
                // ephems.emplace(obs->sat, ephem_it);
                bag.write("/ublox_driver/glo_ephem", ros::Time(obs_it.t), glo_ephem_it2msg(ephem_it));
            }
            else{
                ephem_it.ephem = std::dynamic_pointer_cast<Ephem>(new_ephem);
                // ephems.emplace(obs->sat, ephem_it);
                // 经过上面的判断和处理，已经得到了最新的星历数据，接下来需要写入bag
                bag.write("/ublox_driver/ephem", ros::Time(obs_it.t), ephem_it2msg(ephem_it));
            }
        }
        // else
        //     //不存在更新的星历，则直接不用处理
        // 消息添加进去
    }


    void init_imu_iterator(IMUIterator& it, const string& path) {
        it.file.open(path);
        // it.valid = false;//确保一开始数据状态无效，防止未初始化就使用。
        string header_line;
        getline(it.file, header_line);    // 跳过 CSV 标题行
        read_next_imu(it);  // 读第一条
    }
    void read_next_imu(IMUIterator& it) {
        string line;
        if (getline(it.file, line) && !line.empty()) {
            replace(line.begin(), line.end(), ',', ' ');
            istringstream ss(line);
            ss >> it.t >> it.ax >> it.ay >> it.az >> it.wx >> it.wy >> it.wz;
            it.valid = true;
        }
        else
            it.valid = false;
    }
    sensor_msgs::Imu imu2msg(const IMUIterator& it){
        sensor_msgs::Imu msg;
        msg.header.stamp = ros::Time(it.t);
        msg.linear_acceleration.x = it.ax;
        msg.linear_acceleration.y = it.ay;
        msg.linear_acceleration.z = it.az;
        msg.angular_velocity.x = it.wx;
        msg.angular_velocity.y = it.wy;
        msg.angular_velocity.z = it.wz;
        return msg;
    }

    void init_image_iterator(ImageIterator& it, const string& csv_path, 
        const string& video_path) {
        it.csv_file.open(csv_path);
        it.video_cap.open(video_path);
        // it.valid = false;

        // 跳过 CSV 标题行
        string header_line;
        getline(it.csv_file, header_line);

        read_next_image(it); // 读第一帧 + 第一行数据
    }
    void read_next_image(ImageIterator& it) {
        string line;
        if (getline(it.csv_file, line) && it.video_cap.read(it.current_frame)) {
            // 转换为灰度单通道图像
            cv::cvtColor(it.current_frame, it.current_frame, cv::COLOR_BGR2GRAY);
            // 解析 CSV 行
            replace(line.begin(), line.end(), ',', ' ');
            istringstream ss(line);
            ss >> it.t >> it.frame_id >> it.width >> it.height >> it.encoding;
            it.valid = true;
        } else {
            it.valid = false;
        }
    }
    sensor_msgs::Image image2msg(const ImageIterator& it){
        sensor_msgs::Image msg;
        msg.header.stamp = ros::Time(it.t);  // 时间戳
        msg.height = it.height;              // 图像高度
        msg.width = it.width;                // 图像宽度
        msg.encoding = it.encoding;          // 编码格式，这里是灰度图像mono8
        msg.step = it.width;             // 每行字节数，如果是彩色，需要设置为it.width*3

        size_t size = msg.height * msg.step;
        msg.data.resize(size);               // 调整 data 大小

        if (!it.current_frame.empty()) {
            memcpy(msg.data.data(), it.current_frame.data, size);
        }

        return msg; 
    }

    //GNSS观测值处理
    void init_obs_iterator(GNSSIterator& it, const std::string& path){
        //先打开文件，并且读取一条数据
        it.rinex_file.open(path);
        //先把头文件读完，直到遇到"END OF HEADER"退出循环
        string rinex_line;
        //下面这一部分，直接使用的rinex2obs函数
        // std::map<uint8_t, std::vector<std::string>> sys2type;//直接放在cpp文件开头，卫星标记对应的观测值列表，比如C1C L1C D1C S1C C2S L2S D2S S2S
        uint8_t sys_char = 0;
        while (getline(it.rinex_file, rinex_line))
        {
            if (rinex_line.find("RINEX VERSION / TYPE") != std::string::npos && rinex_line.find("3.04") == std::string::npos)
            {
                LOG(ERROR) << "Only RINEX 3.04 is supported for observation file";
                return;
            }
            else if (rinex_line.find("SYS / # / OBS TYPES") != std::string::npos)
            {
                if (rinex_line.at(0) != ' ')
                {
                    sys_char = rinex_line.at(0);
                    sys2type.emplace(sys_char, std::vector<std::string>());
                }
                for (size_t i = 0; i < 13; ++i)
                    if (rinex_line.substr(7+4*i, 3) != "   ")
                        sys2type.at(sys_char).emplace_back(rinex_line.substr(7+4*i, 3));
            }
            else if (rinex_line.find("END OF HEADER") != std::string::npos)  break;
        }
        read_next_obs(it);
    }
    void read_next_obs(GNSSIterator& it){
        //先标记为false，只要能进入循环，就改成true
        it.valid=false;
        string rinex_line;
        //是不是需要把it里面的数据全部清空
        it.rinex_meas.clear();
        // rinex_line2obs();原作者甚至给准备好了
        if (getline(it.rinex_file, rinex_line))
        {
            it.valid=true;//进入循环了，就已经说明数据有效了
            //TODO：开头这两句什么意思？
            LOG_IF(FATAL, rinex_line.at(0) != '>') << "Invalid Observation record " << rinex_line;
            LOG_IF(FATAL, rinex_line.at(31) != '0') << "Invalid Epoch data " << rinex_line.at(31)-48;
            std::vector<double> epoch_time;
            epoch_time.emplace_back(std::stod(rinex_line.substr(2, 4)));
            epoch_time.emplace_back(std::stod(rinex_line.substr(7, 2)));
            epoch_time.emplace_back(std::stod(rinex_line.substr(10, 2)));
            epoch_time.emplace_back(std::stod(rinex_line.substr(13, 2)));
            epoch_time.emplace_back(std::stod(rinex_line.substr(16, 2)));
            epoch_time.emplace_back(std::stod(rinex_line.substr(18, 11)));
            gtime_t obs_time = epoch2time(&(epoch_time[0]));
            //给这一次观测的时间戳赋值，把gtime_t转换成double，是这样转换吗？
            // it.t = static_cast<double>(obs_time.time) + obs_time.sec;
            it.t = time2sec(gpst2utc(obs_time));
            // fprintf(stdout, "第一个时间戳对应的UTC时间为：%.4f\n", it.t);
            const int num_obs = std::stoi(rinex_line.substr(32, 3));
            // std::vector<ObsPtr> meas;
            //读取1个历元下每一颗卫星的观测值
            for (int i = 0; i < num_obs; ++i)
            {
                LOG_IF(FATAL, !std::getline(it.rinex_file, rinex_line)) << "Incomplete RINEX file";
                ObsPtr obs = rinex_line2obs(rinex_line, sys2type);
                if (!obs || obs->freqs.empty())  continue;
                obs->time = obs_time;
                it.rinex_meas.emplace_back(obs);
            }
            // fprintf(stdout, "for循环之后：第一个时间戳对应的UTC时间为：%.4f\n", it.t);
            // it.rinex_meas.emplace_back(meas);
        }

    }
    GnssMeasMsg obs2msg(const GNSSIterator& it){
        GnssMeasMsg msg=meas2msg(it.rinex_meas);
    
        return msg;
    }

    //星历处理
    void init_ephem_iterator(const std::string path){
        rinex2ephems(path, sat2ephem);
    }
    //输入这个卫星对应的星历，和上一次添加的时间信息，得到新的时间，和结果的单个星历数据块，并返回true。
    //如果没有更新的星历数据，直接返回false
    //last_t是上一次写在消息里的时间
    //obs_t是这一次观测值对应的时间
    bool ephem_filter(const vector<EphemBasePtr>& ephem, double last_t,double obs_t, EphemBasePtr& result_ephem, double& result_t){
        if(ephem.empty())//如果传入的星历列表为空，直接返回False
            return false;
        //开头先进行初始化
        result_ephem = nullptr;
        result_t = 0.0;

        //注意时间检查的时toe，而不是ttr，因为导航文件根本没有记录这个
        //注意判断条件，星历参考时间toe，比当前的观测时间早，并且比上一次记录的星历晚。那么需要两层判断
        //先将结果判断标记为False，默认没有更新的星历
        bool result = false;
        for(auto m: ephem){
            // 检查每一个的时间toe
            double toe=time2sec(gpst2utc(m->toe));
            if( toe<= last_t)//比输入时间更旧，说明不是更新的星历
                continue;
            else{
                if(toe>obs_t){ // 如果已经超过了观测值，那么不用继续往下找了
                    break;
                }
                result=true;
                result_t=toe;
                // fprintf(stdout,"找到了更新的星历，时间为：%.4f\n",toe);
                // result_ephem=m;
                // result_ephem = std::static_pointer_cast<Ephem>(m);//强制转换为派生类
                result_ephem = m;
                // break;//找到了最近的新星历，所以退出循环
            }
        }
        // fprintf(stdout,"最终找到的最新的星历：%.4f\n",result_t);
        return result;
    }
    // 变量->消息
    GnssEphemMsg ephem_it2msg(const EphemIterator& it){
        if(!it.is_glo){
            GnssEphemMsg msg = ephem2msg(it.ephem);
            return msg;
        }
        else{
            cout<<"是GLONASS卫星，需要使用glo_ephem2msg函数"<<endl;
            return GnssEphemMsg();
        }
    }
    GnssGloEphemMsg glo_ephem_it2msg(const EphemIterator& it){
        if(it.is_glo){
            GnssGloEphemMsg msg = glo_ephem2msg(it.glo_ephem);
            return msg;
        }
        else{
            cout<<"不是GLONASS卫星"<<endl;
            return GnssGloEphemMsg();
        }
    }



}