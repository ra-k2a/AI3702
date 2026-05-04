#include <ros/ros.h>
#include <iostream>
#include <geometry_msgs/PoseStamped.h>
#include <eigen3/Eigen/Core>
#include <sensor_msgs/JointState.h>
#include<math.h>
#include "dynamixel_workbench_msgs/DynamixelCommand.h"
#include "dynamixel_workbench_msgs/DynamixelStateList.h"
#include "parallel_kinematics.h"
using namespace Eigen;
using namespace std;
using namespace std;
geometry_msgs::PoseStamped state_msg;

dynamixel_workbench_msgs::DynamixelCommand Dynamixel_msg3;

int dynamixel_limit(int Binary,int number)
{
  if(number == 1)
  {
    if(Binary > 6000)
      Binary = 6000;
    if(Binary < -7000)
      Binary = -7000;
  }
  return Binary;
}


int main(int argc, char** argv)
{
  ros::init(argc, argv, "dynamixel_teleoperation");
  ros::NodeHandle node_handle;

  ros::Rate loop_rate(30);
  double rate = 50;
  int initial_position = 17000;
  ros::ServiceClient DynamixelClient = node_handle.serviceClient<dynamixel_workbench_msgs::DynamixelCommand >("/dynamixel_workbench/dynamixel_command");

  Dynamixel_msg3.request.command =' ';
  Dynamixel_msg3.request.id = 1;
  Dynamixel_msg3.request.addr_name ="Goal_Position";
  Dynamixel_msg3.request.value = initial_position;//正转为负方向

  DynamixelClient.call(Dynamixel_msg3);
  double pi = 3.1415926;
  for(int l=1;l<3;l++)
  {
    double number = 1;
  while(ros::ok())
  {
    Dynamixel_msg3.request.value = initial_position + 3000*sin(double(number/(rate*10.0)*2*pi));
    if(number== rate*10)break;
    number = number + 1;

//    cout<<"number:"<<number<<endl;
    cout<<"value:"<<Dynamixel_msg3.request.value<<endl;

    DynamixelClient.call(Dynamixel_msg3);
//    loop_rate.sleep();
  }
  }
  Dynamixel_msg3.request.value = initial_position;
  DynamixelClient.call(Dynamixel_msg3);
  cout<<"end"<<endl;
}
