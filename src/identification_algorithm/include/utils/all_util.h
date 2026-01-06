#ifndef ALL_UTIL_H
#define ALL_UTIL_H
#include <ros/ros.h>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <vector>
#include <iostream>
#include <fstream>
#include <sstream>
#include <chrono>
#include <filesystem>
#include <geometry_msgs/WrenchStamped.h>

using Pose =  Eigen::Isometry3d;
using Vector6d = Eigen::Matrix<double, 6, 1>;

// ****************************************工具函数*****************************************************

/**
 * @brief 负载参数结构体
 * G 负载重量，L 负载在基座标系下XYZ3个方向上的分量
 * U,V 基座标系安装的rx、ry的倾角
 * mass_center 负载在六维力传感器下的质心
 * zero_point 六维力传感器的零点
 */
struct IdentificationParam
{
    double G;
    Eigen::Vector3d L;
    double U,V;
    Eigen::Vector3d mass_center;
    Vector6d zero_point;
};

/**
 * @brief 打印Vetor向量
 * 
 * @param data 
 * @param rad2anlge 表示打印数据显示由弧度转为角度
 */
void PrintVector(const std::vector<double> &data,bool rad2anlge=false)
{
    if (data.empty())
    {
        std::cerr<<"【错误】打印数据输入有误！\n";
        return;
    }
    double scale = 1.0;
    if (rad2anlge)
    {
        scale = 180 / M_PI;
    }
    for (size_t i = 0; i < data.size(); i++)
    {   
        std::cout<<data[i] * scale<<"  ";
        if (i==data.size()-1)
        {
            std::cout<<"\n";
        }
    }
}

/**
 * @brief 位置+旋转矢量转为3D刚体变换即位姿 目前位置单位使用m
 * 
 * @param tcp_pose 
 * @return Pose 
 */
Pose RotVec2Pose(const std::vector<double> &tcp_pose)
{
    Pose pose = Eigen::Isometry3d::Identity();
    pose.translation().x() = tcp_pose[0];
    pose.translation().y() = tcp_pose[1];
    pose.translation().z() = tcp_pose[2];

    Eigen::Vector3d r(tcp_pose[3],tcp_pose[4],tcp_pose[5]);
    double theta = r.norm();

    if (theta > 1e-12)
    {
        Eigen::Vector3d axis = r / theta;
        pose.linear() = Eigen::AngleAxisd(theta, axis).toRotationMatrix();
    }
    else
    {
        pose.linear() = Eigen::Matrix3d::Identity();
    }

    return pose;
}

/**
 * @brief 旋转矢量转为旋转矩阵 
 * 
 * @param rx 
 * @param ry 
 * @param rz 
 * @return Eigen::Matrix3d 
 */
Eigen::Matrix3d RotVec2RotMat(double rx, double ry, double rz)
{   
    Eigen::Matrix3d R;
    Eigen::Vector3d r(rx,ry,rz);
    double theta = r.norm();

    if (theta > 1e-12)
    {
        Eigen::Vector3d axis = r / theta;
        R = Eigen::AngleAxisd(theta, axis).toRotationMatrix();
    }
    else
    {
        R = Eigen::Matrix3d::Identity();
    }

    return R;
}

/**
 * @brief rpy角转为旋转向量
 * 
 * @param roll 
 * @param pitch 
 * @param yaw 
 * @param degree2rad 度转弧度标志，默认传参为rad，不进行转换 
 * @return Eigen::Vector3d 
 */
Eigen::Vector3d RPY2RotVec(double roll,double pitch,double yaw,bool degree2rad=false)
{   
    if (degree2rad)
    {
        roll *= M_PI / 180.0;
        pitch *= M_PI / 180.0;
        yaw *= M_PI / 180.0;
    }
    
    Eigen::Matrix3d R = Eigen::AngleAxisd(yaw,Eigen::Vector3d::UnitZ()).toRotationMatrix() * 
                        Eigen::AngleAxisd(pitch,Eigen::Vector3d::UnitY()).toRotationMatrix() * 
                        Eigen::AngleAxisd(roll,Eigen::Vector3d::UnitX()).toRotationMatrix();
    // std::cout<<"旋转矩阵：\n"<<R<<std::endl;
    Eigen::AngleAxisd aa(R);
    double theta = aa.angle();
    Eigen::Vector3d axis = aa.axis();
    // 旋转向量 = 角度 * 轴  即模长*单位向量
    return theta * axis; 
}

/**
 * @brief 由向量计算其反对称矩阵，并扩充单位矩阵为6*6，对应公式5中的矩阵块
 * 
 * @param v 
 * @return Eigen::MatrixXd 
 */
Eigen::MatrixXd MatTrans(const Eigen::Vector3d& v) {
    Eigen::MatrixXd m(3,6);
    m <<     0,  v.z(),  -v.y(),1.0, 0.0, 0.0,
          -v.z(),     0, v.x(), 0.0, 1.0, 0.0,
         v.y(),  -v.x(),     0.0 ,0.0, 0.0, 1.0;
    return m;
}





// ****************************************工具类*****************************************************
/**
 * @brief 文件管理对象
 * 
 */
class FileManager
{
    public:
        FileManager(){};

        // 可选择同时创建多个文件夹
        FileManager(const std::vector<std::string> &data_path_list_)
        {
            for(size_t i=0;i<data_path_list_.size();i++)
            {
                bool result =  CreateDirectory(data_path_list_[i]);
                if(!result)break;
            }
            std::cout<<"文件夹创建完毕!\n";
        };
        // 创建文件夹
        bool CreateDirectory(const std::string& dir_path); 
        // 在文件夹内创建文件，并追加数据
        void AppendFileRsc(const std::string& filename, const std::vector<double>& data); 
        void AppendFileData(const std::string& filename, const std::vector<double>& data); 
};

/**
 * @brief 创建文件夹（支持多级目录）
 * @param dir_path 目标文件夹路径
 * @return 是否创建成功
 */
bool FileManager::CreateDirectory(const std::string& dir_path) {
    try {
        // std::filesystem::create_directories：递归创建所有不存在的父目录
        if (std::filesystem::exists(dir_path)) {
            std::cerr << "文件夹已存在： " << dir_path.c_str() << std::endl;
            return true;
        }
        std::filesystem::create_directories(dir_path);
        return true;
    } catch (const std::filesystem::filesystem_error& e) {
        std::cerr << "文件夹创建失败： " << dir_path.c_str() << std::endl;
        return false;
    }
};

/**
 * @brief 在文件夹内创建文件，并追加RSC往复式S型数据,仅针对单个关节的轨迹
 * @param filename 文件名
 * @param data 数据
 */
void FileManager::AppendFileRsc(const std::string& filename, const std::vector<double>& data) {
    //以追加模式(ios::app)打开文件，不存在则创建，存在则在末尾添加
    std::ofstream outFile(filename, std::ios::app);
    if (!outFile.is_open()) {
        std::cerr << "错误：无法打开文件 " << filename << std::endl;
        return;
    }
    for (size_t i = 0; i < data.size(); ++i) {
        outFile << data[i];  
        outFile << "\n";
    }
    // 关闭文件
    outFile.close();
    // std::cout << "数据已成功追加到 " << filename << std::endl;
};

/**
 * @brief 在文件夹内创建文件（若有文件则不创建，直接追加数据），并追加机械臂所有关节的数据，每调用一次保存一个时间点的关节状态数据
 * 
 * @param filename 
 * @param data 
 */
void FileManager::AppendFileData(const std::string& filename, const std::vector<double>& data)
{
    std::ofstream outFile(filename, std::ios::app);
    if (!outFile.is_open()) {
        std::cerr << "错误：无法打开文件 " << filename << std::endl;
        return;
    }
    for (size_t i = 0; i < data.size(); ++i) {
        outFile << data[i];  
        if (i != data.size() - 1) {
            outFile << " "; 
        }
    }
    outFile << "\n";
    // 关闭文件
    outFile.close();
}


/**
 * @brief 订阅传感器数据，在ft坐标系下
 * 
 */
class Netft
{
private:
    ros::NodeHandle nh;
    ros::Subscriber sub_ft;
public:

    std::vector<double> ft_data;

    Netft(ros::NodeHandle &nh_):nh(nh_)
    {
        sub_ft = nh.subscribe("netft_data",100, &Netft::netftCallback, this);
        ft_data.resize(6);
    };
    void netftCallback(const geometry_msgs::WrenchStamped::ConstPtr& data)
    {
        ft_data.at(0) = data->wrench.force.x;
        ft_data.at(1) = data->wrench.force.y;
        ft_data.at(2) = data->wrench.force.z;
        ft_data.at(3) = -data->wrench.torque.x;
        ft_data.at(4) = data->wrench.torque.y;
        ft_data.at(5) = data->wrench.torque.z; 
    }
};

#endif