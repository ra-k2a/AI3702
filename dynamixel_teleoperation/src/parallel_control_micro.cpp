#include<math.h>
#include<cstring>
#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <fstream>
#include <iomanip>
#include "dynamixel_workbench_msgs/DynamixelCommand.h"
#include "dynamixel_workbench_msgs/DynamixelStateList.h"
#include "socket.h"
#include "parallel_kinematics.h"

using namespace Eigen;
using namespace std;
Vector3i dynamixel_state;
bool dynamixel_flag;
int initial_value1 = 3979;
int initial_value2 = 707;
int initial_value3 = 1306;

int dynamixel_limit(int Binary,int number)
{
  double limit_up_1 = initial_value1 + 4096*8/4;
  double limit_down_1 = initial_value1 - 4096*8/4;
  double limit_up_2 = initial_value2 + 4096*8/4;
  double limit_down_2 = initial_value2 - 4096*8/4;
  double limit_up_3 = initial_value3 + 4096*8/4;
  double limit_down_3 = initial_value3 - 4096*8/4;

  if(number == 1)
  {
    if(Binary > limit_up_1)
      Binary = limit_up_1;
    if(Binary < limit_down_1)
      Binary = limit_down_1;
  }
  else if( number == 2)
  {
    if(Binary > limit_up_2)
      Binary = limit_up_2;
    if(Binary < limit_down_2)
      Binary = limit_down_2;
  }
  else if( number == 3)
  {
    if(Binary > limit_up_3)
      Binary = limit_up_3;
    if(Binary < limit_down_3)
      Binary = limit_down_3;
  }
  return Binary;
}

void dynamixel_state_callback(const dynamixel_workbench_msgs::DynamixelStateList state)
{
  dynamixel_state[0] = state.dynamixel_state[0].present_position;
  dynamixel_state[1] = state.dynamixel_state[1].present_position;
  dynamixel_state[2] = state.dynamixel_state[2].present_position;
  for(int i=0;i<3;i++)
  {
    if(abs(dynamixel_state[i])>10000)
      dynamixel_state[i] = (dynamixel_state[i])%4096;
  }
  dynamixel_flag = true;
}

int main(int argc, char** argv)
{
  ros::init(argc, argv, "parallel_control_micro");
  ros::NodeHandle node_handle;
  ros::Rate loop_rate(1);

  Vector3d p1,p2;
  Quaterniond q1,q2;

  //从客户端接受消息
  char recv_buf[BUFSIZ];//数据接收缓冲区
  int client_sockfd = tcp_socket("192.168.59.1",5257);

  dynamixel_workbench_msgs::DynamixelCommand Dynamixel_msg1,Dynamixel_msg2,Dynamixel_msg3;
  ros::ServiceClient DynamixelClient = node_handle.serviceClient<dynamixel_workbench_msgs::DynamixelCommand >("/dynamixel_workbench/dynamixel_command");
  ros::Subscriber Dynamixel_sub = node_handle.subscribe("/dynamixel_workbench/dynamixel_state",100,dynamixel_state_callback);

  ros::Publisher Debug_pub = node_handle.advertise<geometry_msgs::PoseStamped>("/debug/data",10);
  ros::Publisher Debug_pub1 = node_handle.advertise<geometry_msgs::PoseStamped>("/debug/data1",10);
  geometry_msgs::PoseStamped debug_data,debug_data1;

  while(ros::ok()&&dynamixel_flag==false)
  {
    loop_rate.sleep();
    ros::spinOnce();
  }

  Dynamixel_msg1.request.command =' ';
  Dynamixel_msg1.request.id = 1;
  Dynamixel_msg1.request.addr_name ="Goal_Position"; //
  Dynamixel_msg1.request.value = initial_value1;//正转为负方向

  Dynamixel_msg2.request.command =' ';
  Dynamixel_msg2.request.id = 2;
  Dynamixel_msg2.request.addr_name ="Goal_Position"; //
  Dynamixel_msg2.request.value = initial_value2;//正转为正方向

  Dynamixel_msg3.request.command =' ';
  Dynamixel_msg3.request.id = 3;
  Dynamixel_msg3.request.addr_name ="Goal_Position"; //
  Dynamixel_msg3.request.value = initial_value3;//正转为负方向


  double id_position_1 = dynamixel_state[0];
  double id_position_2 = dynamixel_state[1];
  double id_position_3 = dynamixel_state[2];

  while(ros::ok())
  {

    int len=recv(client_sockfd,recv_buf,BUFSIZ,0);
    if(len > 0){
      recv_buf[len]='\0';
//      cout<<"Received："<<recv_buf<<" ，Info Length："<<len<<endl;
    }
      vector<string> pose_id = split(recv_buf,";");
      vector<string> pose_id_0, pose_id_1;
    if(pose_id.size()>1){
       pose_id_0= split(pose_id[0]," ");
       pose_id_1 = split(pose_id[1]," ");
    }
    else
      continue;
    cout<<"test"<<endl;

    if(pose_id_1.size()>8 && pose_id_0.size()>8)
    {
      cout<<stod(pose_id_0[0])<<endl;
      if(stod(pose_id_1[0])==1695)
      {
        vector<string> pose_id_stemp = pose_id_0;
        pose_id_0 = pose_id_1;
        pose_id_1 = pose_id_stemp;
      }
      if(stod(pose_id_0[0])==1695 && stod(pose_id_1[0])==38505)
      {
        p1[0]=stod(pose_id_0[2])*0.001;p1[1]=stod(pose_id_0[3])*0.001;p1[2]=stod(pose_id_0[4])*0.001;
        q1.w()= stod(pose_id_0[5]);
        q1.x()= stod(pose_id_0[6]);
        q1.y()= stod(pose_id_0[7]);
        q1.z()= stod(pose_id_0[8]); //1695

        p2[0]=stod(pose_id_1[2])*0.001;p2[1]=stod(pose_id_1[3])*0.001;p2[2]=stod(pose_id_1[4])*0.001;
        q2.w()= stod(pose_id_1[5]);
        q2.x()= stod(pose_id_1[6]);
        q2.y()= stod(pose_id_1[7]);
        q2.z()= stod(pose_id_1[8]);//38505
      }
      else
        continue;

    }
    else
      continue;

    //macro
    Matrix4d B2Cam = MatrixXd::Identity(4, 4);
    B2Cam<<    -0.0942771,    0.666885,   -0.739173, -0.00450944,
        0.99456,   0.0300515,  -0.0997376, -0.00351376,
     -0.0443002,   -0.744554,    -0.66609,    0.312408,
              0,           0,           0,           1;



    //target pose
    Matrix4d Target_pose = MatrixXd::Identity(4,4);
    Target_pose <<   1, -0.003, 0.006, 0.06055,
                    -0.003, 0.538, 0.843, 0.07421,
                    -0.006, -0.843, 0.539, -0.07308,
                     0,       0,        0,  1.0000;


    Matrix4d Marker1=MatrixXd::Identity(4, 4);
    Matrix4d Marker2=MatrixXd::Identity(4, 4);
    Marker1.block(0,0,3,3) = q1.toRotationMatrix();
    Marker1.block(0,3,3,1) = p1;
    Marker2.block(0,0,3,3) = q2.toRotationMatrix();
    Marker2.block(0,3,3,1) = p2;

    Matrix4d parallel_pose = parallel_pose_calculate(Marker1, Marker2);
    Matrix4d base_pose = base_pose_calculate(Marker2);
    base_pose = B2Cam*base_pose;
    Matrix4d parallel_pose_target = parallel_pose_calculate_from_target(Target_pose, base_pose,parallel_pose);

    cout<<"parallel_pose"<<parallel_pose<<endl;
    cout<<"parallel_pose_target"<<parallel_pose_target<<endl;

    Matrix4d T_Er = parallel_pose.inverse()*parallel_pose_target;

    Matrix3d parallel_pose_rotation = parallel_pose.block(0,0,3,3);
    Vector3d pose_rpy1 = transR2RPY(parallel_pose_rotation,"xyz");
    cout<<"pose_rpy1:"<<pose_rpy1.transpose()<<endl;

    Vector3d L_current = parallel_inverse(parallel_pose);

    //inverse calculation
    Matrix3d R_Er = T_Er.block(0,0,3,3);
    Vector3d Erpy = transR2RPY(R_Er,"xyz");

    VectorXd dEP(6);//
    dEP<< 0,0,0,Erpy[0],Erpy[1],0;
    Vector3d dL;
    cout<<"dEP"<<dEP.transpose()<<endl;

    if(dEP.head(3).norm()>0.0015 || dEP.tail(3).norm()>0.03)
    {

      MatrixXd Jep = Jac_Velocity_calculation(parallel_pose);
      if(dEP.head(3).norm()< 0.003 || dEP.tail(3).norm()<0.06)
        dL=Jep*dEP*0.15;
      else
        dL=Jep*dEP*0.1;

      for(int i=0;i<3;i++)
      {
        if(fabs(dL[i]>0.001))
        {
         if(dL[i]>0)
           dL[i] = 0.001;
         else
           dL[i] = -0.001;
        }
      }
    }
    else
      dL << 0, 0, 0;

    cout<<"dL:"<<dL.transpose()<<endl;
    double lanmuda = 4096;
    Dynamixel_msg1.request.value = id_position_1 + dL[0]*1000/4.0*lanmuda;
    Dynamixel_msg2.request.value = id_position_2 + dL[2]*1000/4.0*lanmuda;
    Dynamixel_msg3.request.value = id_position_3 + dL[1]*1000/4.0*lanmuda;

    Dynamixel_msg1.request.value = dynamixel_limit(Dynamixel_msg1.request.value, 1);
    Dynamixel_msg2.request.value = dynamixel_limit(Dynamixel_msg2.request.value, 2);
    Dynamixel_msg3.request.value = dynamixel_limit(Dynamixel_msg3.request.value, 3);

    cout<<"Dynamixel_msg1.request.value"<<Dynamixel_msg1.request.value<<endl;
    cout<<"Dynamixel_msg2.request.value"<<Dynamixel_msg2.request.value<<endl;
    cout<<"Dynamixel_msg3.request.value"<<Dynamixel_msg3.request.value<<endl;

    DynamixelClient.call(Dynamixel_msg1);
    DynamixelClient.call(Dynamixel_msg2);
    DynamixelClient.call(Dynamixel_msg3);
    id_position_1 = Dynamixel_msg1.request.value;
    id_position_2 = Dynamixel_msg2.request.value;
    id_position_3 = Dynamixel_msg3.request.value;

    ros::spinOnce();
    loop_rate.sleep();
  }
  close(client_sockfd);
}
