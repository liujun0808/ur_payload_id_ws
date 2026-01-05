#include <ros/ros.h>
#include <ur_rtde/rtde_control_interface.h>
#include <ur_rtde/rtde_receive_interface.h>
#include "utils/all_util.h"


std::string folder_path;

int main(int argc, char  **argv)
{   
    ros::init(argc,argv,"payload_identification");
    ros::NodeHandle nh;
    Netft net_ft(nh);
    ros::AsyncSpinner spinner(1);
    spinner.start();
    ur_rtde::RTDEControlInterface rtde_control("192.168.1.2");
    ur_rtde::RTDEReceiveInterface rtde_receive("192.168.1.2");
    FileManager file_manager;
    // 采集的数据文件夹用时间戳命名
    ros::Time current_time = ros::Time::now();
    auto sec = static_cast<std::time_t>(current_time.toSec());
    std::tm local_tm = *std::localtime(&sec);
    std::stringstream ss;
    ss << std::put_time(&local_tm, "%Y%m%d_%H%M%S");
    folder_path = "src/identification_algorithm/data/" + ss.str();
    file_manager.CreateDirectory(folder_path);

    // 定义姿态列表
    std::vector<double>  home = {1.28617, -1.52947, -1.49351,  -1.68921,  1.56849,  -0.281261};
    rtde_control.moveJ(home); // 初始化位姿
    std::vector<double>  actual_pose_vec = rtde_receive.getActualTCPPose();
    std::vector<std::vector<double>> orien_list;
    orien_list = {{ -37.76, -63.44, -50.77},{-60, 0.0, 0.0}, {-37.76, 63.44, 50.77},{ 0.0, 90.0, 60.0},{-37.76,-116.56,-129.23}
                    ,{-60.0, -180.0,-180.0},{ -37.76, 116.56, 129.23},{0.0, 90.0, 120.0}};

    // 运行 
    for (size_t i = 0; i < orien_list.size(); i++)
    {   
        // 定义文件名
        std::stringstream ss_ft, ss_rotation;
        std::string filename_ft,filename_rotation;
        ss_ft << folder_path<<"/ft_data_" << i << ".txt";
        ss_rotation<< folder_path<<"/rotation_data_" << i << ".txt";
        filename_ft = ss_ft.str();
        filename_rotation = ss_rotation.str();

        std::vector<double>  target_pose_vec = actual_pose_vec;
        Eigen::Vector3d temp_vec =  RPY2RotVec(orien_list[i][0], orien_list[i][1], orien_list[i][2],true);
        target_pose_vec[3] = temp_vec[0];
        target_pose_vec[4] = temp_vec[1];
        target_pose_vec[5] = temp_vec[2];
        rtde_control.moveL(target_pose_vec,0.05);
        ros::Duration(2.0).sleep();
        for (int j = 0; j < 500; j++)
        {   
            std::vector<double>  temp_pose = rtde_receive.getActualTCPPose();
            std::vector<double>  actual_orien_vec = {temp_pose[3],temp_pose[4],temp_pose[5]};
            file_manager.AppendFileData(filename_ft,net_ft.ft_data);
            file_manager.AppendFileData(filename_rotation,actual_orien_vec);
            ros::Duration(0.001).sleep();
        }
        rtde_control.moveJ(home);
    }
    ros::shutdown();
    return 0;
}
