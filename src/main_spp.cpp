#include <rosbag/bag.h>
#include <rosbag/view.h>
#include <rinex_helper.hpp>
#include <gnss_ros.hpp>
#include <ros/time.h> // 时间范围过滤，先处理前30秒的数据
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/Image.h>

#include <gnss_constant.hpp>
#include <gnss_utility.hpp>
#include <gnss_spp.hpp>
#include <rinex_helper.hpp>

using namespace std;
using namespace gnss_modified;

#define INPUT_OBS_FILEPATH "/root/GNSSModified_ws/src/gnss_modified/output/rinex.obs"
#define INPUT_EPHEM_FILEPATH "/root/GNSSModified_ws/src/gnss_modified/output/rinex.nav"
#define OUTPUT_POSITION_FILEPATH "/root/GNSSModified_ws/src/gnss_modified/output/spp.pos"

vector<vector<ObsPtr>> rinex_meas;//从文件中读取得到的所有观测值信息
std::map<uint32_t, std::vector<EphemBasePtr>> sat2ephem; // 统一存储星历的字典

// 修正声明，与定义的参数签名完全一致
void find_best_ephem(double obs_t, uint32_t sat, const map<uint32_t, vector<EphemBasePtr>>& sat2ephem, EphemBasePtr& best_ephem);

int main(){
    //先新建定位结果文件
    FILE* pos_file = fopen(OUTPUT_POSITION_FILEPATH, "w");
    if (pos_file == nullptr) { // 检查文件是否打开成功
        fprintf(stderr, "无法打开输出文件：%s\n", OUTPUT_POSITION_FILEPATH);
        return -1;
    }
    //首先读取数据，加载进来
    rinex2obs(INPUT_OBS_FILEPATH, rinex_meas);
    rinex2ephems(INPUT_EPHEM_FILEPATH, sat2ephem);



    //是不是定位之前需要找到最近的星历？
    for(auto m: rinex_meas){//遍历每一个历元的观测值
        std::vector<ObsPtr> L1_obs;
        std::vector<EphemBasePtr> L1_ephems;
        vector<EphemBasePtr> ephems;
        //对于这个历元的观测值，得到每一行观测值（即每个卫星）对应的星历列表，并按顺序添加到列表中。
        //注意找到的星历还应该是最新的
        // 提取当前的时间戳，因为每行观测值时间戳都是一致的，直接用第一个
        // double m_t=time2sec(gpst2utc(m[0]->time));
        double m_t=time2sec(m[0]->time); // 使用的时间是GPS时，而不是UTC，也没必要

        //TODO: 这里我没有单独处理L1观测值为空白的情况，先看能不能解算成功
        for(auto satellite: m){
            EphemBasePtr best_ephem;
            find_best_ephem(m_t, satellite->sat, sat2ephem, best_ephem);
            ephems.push_back(best_ephem);
            
        }
        //过滤得到仅仅包含L1的数据
        //这里输入数据，星历列表，不也是一颗卫星对应一个星历列表吗？
        filter_L1(m, ephems, L1_obs, L1_ephems);//这个函数输入参数的确是vector<EphemBasePtr>，也就是多个时间点的星历列表，不需要是一个星历
        // printf("当前历元包含L1观测值%d个，包含L1星历%d个\n", L1_obs.size(),L1_ephems.size());
        //然后还需要电离层参数
        std::vector<double> iono_params;
        rinex2iono_params(INPUT_EPHEM_FILEPATH, iono_params);
        auto result = psr_pos(L1_obs,L1_ephems,iono_params);
        // printf("位置计算结果为：%.6f,%.6f,%.6f \n", result(0), result(1), result(2));
        //将定位结果写入文件
        // fprintf(pos_file, "%.6f,%.6f,%.6f,%.6f\n", 
        //         m_t,           // 时间戳
        //         result(0),     // X坐标
        //         result(1),     // Y坐标
        //         result(2));    // Z坐标
        Eigen::Vector3d xyz = result.head<3>();
        Eigen::Vector3d blh=ecef2geo(xyz);
        fprintf(pos_file, "%.6f,%.8f,%.8f,%.8f\n", 
                m_t,           // 时间戳
                blh(0),     // B坐标
                blh(1),     // L坐标
                blh(2));    // H坐标
        
        fflush(pos_file); // 可选：强制刷新缓冲区，避免数据丢失
    }

    fclose(pos_file);
    return 0;
}

//找到一个时刻，一个卫星，对应的最佳的星历。
void find_best_ephem(double obs_t, uint32_t sat, const map<uint32_t, vector<EphemBasePtr>>& sat2ephem, EphemBasePtr& best_ephem){
    //那么GLONASS是不是还需要单独处理？
    //还需要进入一轮循环，找到了最新的星历，退出循环
    vector<EphemBasePtr> ephems= sat2ephem.at(sat);// 当前这颗卫星对应的各个时间的星历列表
    for(auto ephem: ephems){
        //如果发现更新的，直接退出
        if(time2sec(ephem->toe)>=obs_t){ // 如果参考时间比观测时间更晚，则直接退出循环
            break;
        }
        best_ephem=ephem;//这里是不是需要先强制类型转换，GLO和另外3个系统星历。
    }
}