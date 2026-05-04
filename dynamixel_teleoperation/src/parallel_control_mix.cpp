#include<math.h>
#include<cstring>
#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <fstream>       //提供文件头文件
#include <iomanip>       //C++输出精度控制
#include <std_msgs/Float64MultiArray.h>
#include "dynamixel_workbench_msgs/DynamixelCommand.h"
#include "dynamixel_workbench_msgs/DynamixelStateList.h"
#include "socket.h"
#include "parallel_kinematics.h"
using namespace Eigen;
using namespace std;
Vector3d dynamixel_state;
bool dynamixel_flag;
double pi = 3.14159;
int initial_value1=2639;
int initial_value2=2260;
int initial_value3=413;

int dynamixel_limit(int Binary,int number)
{
  double limit_up_1 = initial_value1 + 4096*7/4;
  double limit_down_1 = initial_value1 - 4096*7/4;
  double limit_up_2 = initial_value2 + 4096*7/4;
  double limit_down_2 = initial_value2 - 4096*7/4;
  double limit_up_3 = initial_value3 + 4096*7/4;
  double limit_down_3 = initial_value3 - 4096*6/4;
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
  dynamixel_flag = true;
}

int main(int argc, char** argv)
{
  ros::init(argc, argv, "dynamixel_teleoperation");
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
  ros::Publisher Macro_motion_pub = node_handle.advertise<std_msgs::Float64MultiArray>("/thumb_control_signal",10);

  geometry_msgs::PoseStamped debug_data,debug_data1;
  std_msgs::Float64MultiArray macro_msg;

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

  while(ros::ok()&&dynamixel_flag==false)
  {
    loop_rate.sleep();
    ros::spinOnce();
  }

  initial_value1 = dynamixel_state[0];
  initial_value2 = dynamixel_state[1];
  initial_value3 = dynamixel_state[2];

  double id_position_1 = initial_value1;
  double id_position_2 = initial_value2;
  double id_position_3 = initial_value3;

//  DynamixelClient.call(Dynamixel_msg1);
//  DynamixelClient.call(Dynamixel_msg2);
//  DynamixelClient.call(Dynamixel_msg3);


  while(ros::ok())
  {

    int len=recv(client_sockfd,recv_buf,BUFSIZ,0);
    cout<<"test"<<endl;
    if(len > 0){
      recv_buf[len]='\0';
      cout<<"Received："<<recv_buf<<" ，Info Length："<<len<<endl;
    }
    vector<string> pose_id = split(recv_buf,";");
    vector<string> pose_id_0, pose_id_1;
    if(pose_id.size()>1){
       pose_id_0= split(pose_id[0]," ");
       pose_id_1 = split(pose_id[1]," ");
    }
    else
      continue;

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

    Matrix4d B2Cam = MatrixXd::Identity(4, 4);
    B2Cam<<-0.103971,      0.65095,    -0.751967, -0.000375532,
           0.993572 ,   0.0339467,     -0.10799,  -0.00180212,
          -0.0447691,    -0.758361 ,   -0.650296 ,    0.315026,
                 0,          0,          0,          1;



    //target pose
    Matrix4d Target_pose = MatrixXd::Identity(4,4);
    Target_pose <<     0.998,0.026,-0.056,0.04865,
                      0.026,0.655,0.755,0.10922,
                       0.056,-0.755,0.653,-0.07416,
                   0,       0,        0,  1.0000;

    Matrix4d Marker1=MatrixXd::Identity(4, 4);
    Matrix4d Marker2=MatrixXd::Identity(4, 4);
    Marker1.block(0,0,3,3) = q1.toRotationMatrix();
    Marker1.block(0,3,3,1) = p1;
    Marker2.block(0,0,3,3) = q2.toRotationMatrix();
    Marker2.block(0,3,3,1) = p2;

//    Matrix4d target2entrance = MatrixXd::Identity(4, 4);
//    target2entrance.block<3,1>(0,3) << 0, 0, 80*0.001;

    AngleAxisd roll(AngleAxisd(0,Vector3d::UnitX()));
    AngleAxisd pitch(AngleAxisd(-pi/2,Vector3d::UnitY()));
    AngleAxisd yaw(AngleAxisd(-pi/2,Vector3d::UnitZ()));
    Matrix3d Base2MRIR=roll.matrix() *pitch.matrix() * yaw.matrix();
    Matrix4d Base2MRI = MatrixXd::Identity(4, 4);
    Base2MRI.block<3,1>(0,3) << -92*0.001, 50*0.001, -67*0.001;
    Base2MRI.block(0,0,3,3) = Base2MRIR;

    Matrix4d Target_pose_Base = Base2MRI*Target_pose;


    Matrix4d parallel_pose = parallel_pose_calculate(Marker1, Marker2);
    Matrix3d parallel_pose_rotation = parallel_pose.block(0,0,3,3);
    Vector3d parallel_pose_rpy = parallel_pose_rotation.eulerAngles(0,1,2);

    cout<<"parallel_pose"<<parallel_pose<<endl;

    Matrix4d end2needle = MatrixXd::Identity(4, 4);//marker1 to end
    end2needle.block<3,1>(0,3) << 1.67*0.001, -12.89*0.001, -251*0.001;

    Matrix4d base_pose = base_pose_calculate(Marker2);
    base_pose = B2Cam*base_pose;

    Matrix4d Target_pose_end = Target_pose_Base*end2needle.inverse();
    Matrix4d Current_pose_end = base_pose*parallel_pose;

    double theta1 = atan2(-base_pose(2,0),base_pose(0,0));
    double theta2 = atan2(-base_pose(1,2),base_pose(1,1));

    Matrix4d Error_T = Current_pose_end.inverse()*Target_pose_end;
    Matrix3d Error_R =Error_T.block(0,0,3,3);
    Vector3d Error_rpy = transR2RPY(Error_R,"xyz");
    VectorXd dEP(6);//
    dEP<< Error_T.block(0,3,3,1),Error_rpy[0],Error_rpy[1],0;

    cout<<"dEP"<<dEP.transpose()<<endl;
    VectorXd dL(5);//
    if(dEP.head(3).norm()>0.0015 || dEP.tail(3).norm()>0.03)
    {
      MatrixXd Jep = Jac_Velocity_calculation(parallel_pose);

      MatrixXd J = Jac_Velocity_Calculation_Macro(theta1, theta2, dEP);
      MatrixXd J_Robot = Jac_Velocity(Jep, J, base_pose);

      cout<<"J_Robot"<<J_Robot<<endl;
      if(dEP.head(3).norm()< 0.003 || dEP.tail(3).norm()<0.06)
        dL=J_Robot*dEP*0.15;
      else
        dL=J_Robot*dEP*0.1;
      cout<<"test11"<<endl;

      for(int i=2;i<5;i++)
      {
        if(fabs(dL[i]>0.001))
        {
          if(dL[i]>0)
            dL[i] = 0.001;
          else
            dL[i] = -0.001;
        }
      }

      if(abs(dEP[0])>0.002||abs(dEP[1])>0.002)
      {
        if(dL[0]>0.0001)
          dL[0] = 1;
        else if(dL[0]<-0.0001)
          dL[0] = -1;
      }
      if(abs(dEP[0])>0.002||abs(dEP[1])>0.002)
      {
        if(dL[1]>0.0001)
          dL[1] = 1;
        else if(dL[1]<-0.0001)
          dL[1] = -1;
      }
      cout<<"dEp:"<<dEP.transpose()<<endl;
      cout <<"dL" <<dL.transpose()<<endl;
    }
    else
      dL << 0, 0, 0,0,0;



    vector<double> array_test={-dL[0],dL[1]};
    macro_msg.data = array_test;
    Macro_motion_pub.publish(macro_msg);

    double lanmuda = 4096;
    Dynamixel_msg1.request.value = id_position_1 + dL[2]*1000/4.0*lanmuda*0.5;
    Dynamixel_msg2.request.value = id_position_2 + dL[3]*1000/4.0*lanmuda*0.5;
    Dynamixel_msg3.request.value = id_position_3 + dL[4]*1000/4.0*lanmuda*0.5;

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
//  close(client_sockfd);

}
