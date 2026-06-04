# gnss_modified

[] 2026年6月4日，为了参加比赛，暂时删掉了部分代码，后续会恢复。

## 1. 原项目gnss_comm简介
本项目基于 HKUST-Aerial-Robotics 开源的 gnss_modified 改写，原项目提供GNSS原始观测数据处理的基础定义与工具函数，部分依赖RTKLIB，适配ROS Kinetic环境。原作者：CAO Shaozu (shaozu.cao AT gmail.com)

## 2. 依赖库
- C++11 编译器
- ROS Kinetic
- Eigen 3.3.3
- libgoogle-glog-dev

## 3. 自定义修改说明
1. 将ROS 1 bag文件提取为视频+文本文件、IMU文本文件、GNSS观测值
2. 将GNSS观测文件、星历文件、IMU文本文件、视频+文本文件打包成ROS 1 bag
