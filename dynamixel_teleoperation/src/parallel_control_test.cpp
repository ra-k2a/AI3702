#include<math.h>
#include<cstring>
#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <fstream>       //提供文件头文件
#include <iomanip>       //C++输出精度控制
#include "dynamixel_workbench_msgs/DynamixelCommand.h"
#include "dynamixel_workbench_msgs/DynamixelStateList.h"
#include "socket.h"
#include "parallel_kinematics.h"
using namespace Eigen;
using namespace std;
Vector3d dynamixel_state;
bool dynamixel_flag;
geometry_msgs::PoseStamped debug_data,debug_data1;
int dynamixel_limit(int Binary,int number)
{
  if(number == 1)
  {
    if(Binary > 6000)
      Binary = 6000;
    if(Binary < -6000)
      Binary = -6000;
  }
  else if( number == 2)
  {
    if(Binary > 6000)
      Binary = 6000;
    if(Binary < -6000)
      Binary = -6000;
  }
  else if( number == 3)
  {
    if(Binary > 6000)
      Binary = 6000;
    if(Binary < -6000)
      Binary = -6000;
  }
  return Binary;
}

void dynamixel_state_callback(const dynamixel_workbench_msgs::DynamixelStateList state)
{
  dynamixel_state[0] = state.dynamixel_state[0].present_position;
  dynamixel_state[1] = state.dynamixel_state[1].present_position;
  dynamixel_state[2] = state.dynamixel_state[2].present_position;
  dynamixel_flag = true;

}

void debug_data_callback(const geometry_msgs::PoseStamped data)
{
  debug_data = data;
}

void debug_data_callback1(const geometry_msgs::PoseStamped data)
{
  debug_data1 = data;
}

int main(int argc, char** argv)
{
  ros::init(argc, argv, "dynamixel_teleoperation");
  ros::NodeHandle node_handle;
  ros::Rate loop_rate(30);

  Vector3d p1,p2;
  Quaterniond q1,q2;

//  Matrix4d T;
//  T<<    1.0000  , -0.0000  ,  0.0000 ,   0.0000,
//         -0.0000  ,  0.9905   , 0.1376 ,  11.9029,
//         -0.0000 ,  -0.1376  ,  0.9905  , 84.8134,
//               0   ,      0     ,    0  ,  1.0000;
//  Eigen::VectorXd Er(6);
//  Er << 0,0,0.1,0,0,0;
//  Er= Jac_Velocity_calculation(T, Er);


  dynamixel_workbench_msgs::DynamixelCommand Dynamixel_msg1,Dynamixel_msg2,Dynamixel_msg3;
  ros::ServiceClient DynamixelClient = node_handle.serviceClient<dynamixel_workbench_msgs::DynamixelCommand >("/dynamixel_workbench/dynamixel_command");
  ros::Subscriber Dynamixel_sub = node_handle.subscribe("/dynamixel_workbench/dynamixel_state",100,dynamixel_state_callback);

  ros::Subscriber Debug_sub = node_handle.subscribe("/debug/data",100,debug_data_callback);
  ros::Subscriber Debug_sub1 = node_handle.subscribe<>("/debug/data1",100,debug_data_callback1);

  ofstream fout("/home/robotics/catkin_ws/src/data/20221019/1.txt",ios::app);
  ofstream fout1("/home/robotics/catkin_ws/src/data/20221019/2.txt",ios::app);
  ofstream fout2("/home/robotics/catkin_ws/src/data/20221019/3.txt",ios::app);

  Dynamixel_msg1.request.command =' ';
  Dynamixel_msg1.request.id = 2;
  Dynamixel_msg1.request.addr_name ="Goal_Position";
  Dynamixel_msg1.request.value = 323;//正转为负方向

  Dynamixel_msg2.request.command =' ';
  Dynamixel_msg2.request.id = 3;
  Dynamixel_msg2.request.addr_name ="Goal_Position";
  Dynamixel_msg2.request.value = 849;//正转为正方向

  Dynamixel_msg3.request.command =' ';
  Dynamixel_msg3.request.id = 4;
  Dynamixel_msg3.request.addr_name ="Goal_Position";
  Dynamixel_msg3.request.value = 220;//正转为负方向

  DynamixelClient.call(Dynamixel_msg1);
  DynamixelClient.call(Dynamixel_msg2);
  DynamixelClient.call(Dynamixel_msg3);
//  while(ros::ok()&&dynamixel_flag==false)
//  {
//    loop_rate.sleep();
//    ros::spinOnce();
//  }

  while(ros::ok())
  {

//    p1<<-57.8752*0.001, -32.3439*0.001, 256.31*0.001;
//    q1.w()=0.965442; q1.x()=-0.241706; q1.y()=-0.0564883;q1.z()=-0.0794319;
//    p2<<-35.0266*0.001, 60.5295*0.001, 162.507*0.001;
//    q2.w()=0.948473; q2.x()=-0.309409; q2.y()=0.0308361;q2.z()=-0.0609357;
    p1[0] = debug_data.pose.position.x;
    p1[1] = debug_data.pose.position.y;
    p1[2] = debug_data.pose.position.z;

    p2[0] = debug_data1.pose.position.x;
    p2[1] = debug_data1.pose.position.y;
    p2[2] = debug_data1.pose.position.z;


    Eigen::AngleAxisd roll_m1(Eigen::AngleAxisd(debug_data.pose.orientation.w,Eigen::Vector3d::UnitX()));
    Eigen::AngleAxisd pitch_m1(Eigen::AngleAxisd(debug_data.pose.orientation.x,Eigen::Vector3d::UnitY()));
    Eigen::AngleAxisd yaw_m1(Eigen::AngleAxisd(debug_data.pose.orientation.y,Eigen::Vector3d::UnitZ()));
    Eigen::Matrix3d M1_matrix=roll_m1.matrix() *pitch_m1.matrix() * yaw_m1.matrix();

    Eigen::AngleAxisd roll_m2(Eigen::AngleAxisd(debug_data1.pose.orientation.w,Eigen::Vector3d::UnitX()));
    Eigen::AngleAxisd pitch_m2(Eigen::AngleAxisd(debug_data1.pose.orientation.x,Eigen::Vector3d::UnitY()));
    Eigen::AngleAxisd yaw_m2(Eigen::AngleAxisd(debug_data1.pose.orientation.y,Eigen::Vector3d::UnitZ()));
    Eigen::Matrix3d M2_matrix=roll_m2.matrix() *pitch_m2.matrix() * yaw_m2.matrix();

    Matrix4d Marker1=MatrixXd::Identity(4, 4);
    Matrix4d Marker2=MatrixXd::Identity(4, 4);
    Marker1.block(0,0,3,3) = M1_matrix;
    Marker1.block(0,3,3,1) = p1;
    Marker2.block(0,0,3,3) = M2_matrix;
    Marker2.block(0,3,3,1) = p2;



    Matrix4d parallel_deg = MatrixXd::Identity(4, 4);
    Matrix4d parallel_pose = parallel_pose_calculate(Marker1, Marker2);
    Matrix3d rotation_pose = parallel_pose.block(0,0,3,3);
    Vector3d pose_rpy = rotation_pose.eulerAngles(0,1,2);

    for(int i=0;i<3;i++)
    {
      fout << p1[i]; fout << " ";
      fout1 <<p2[i]; fout1 << " ";
      fout2 <<parallel_pose(i,3); fout2 << " ";
    }

    fout << debug_data.pose.orientation.w; fout << " ";
    fout << debug_data.pose.orientation.x; fout << " ";
    fout << debug_data.pose.orientation.y; fout << " "; fout << "\n";

    fout1 << debug_data1.pose.orientation.w; fout1 << " ";
    fout1 << debug_data1.pose.orientation.x; fout1 << " ";
    fout1 << debug_data1.pose.orientation.y; fout1 << " "; fout1 << "\n";

    fout2 << pose_rpy[0]; fout2 << " ";
    fout2 << pose_rpy[1]; fout2 << " ";
    fout2 << pose_rpy[2]; fout2 << " "; fout2 << "\n";

    Vector3d L_current = parallel_inverse(parallel_pose);
    Matrix4d T_Er = parallel_pose.inverse()*parallel_deg;
    Matrix3d R_Er = T_Er.block(0,0,3,3);
    cout <<"L_current" <<L_current.transpose()<<endl;

    //inverse calculation
    Vector3d Erpy = R_Er.eulerAngles(0,1,2);
    VectorXd dEP(6);
    Vector3d dL;
    dEP<< 0, 0, 0.005,0,0,0;
    if(dEP.head(3).norm()>0.0005 || dEP.tail(3).norm()>0.01)
    {
         dL = Jac_Velocity_calculation(parallel_pose, dEP);
        cout <<"dL" <<dL.transpose()<<endl;
    }

    double lanmuda = 4096;
    ros::spinOnce();
    loop_rate.sleep();
  }
  fout.close();
  fout1.close();
  fout2.close();

}
