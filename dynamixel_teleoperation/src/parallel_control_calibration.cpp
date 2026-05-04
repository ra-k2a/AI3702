#include<math.h>
#include<cstring>
#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <fstream>       //提供文件头文件
#include <iomanip>       //C++输出精度控制
#include "socket.h"
#include "parallel_kinematics.h"
using namespace Eigen;
using namespace std;
double pi = 3.14159;

int main(int argc, char** argv)
{
  ros::init(argc, argv, "dynamixel_teleoperation");
  ros::NodeHandle node_handle;
  ros::Rate loop_rate(20);

  Vector3d p1,p2;
  Quaterniond q1,q2;

  //从客户端接受消息
  char recv_buf[BUFSIZ];//数据接收缓冲区
  int client_sockfd = tcp_socket("192.168.59.1",5257);

  ros::Publisher Debug_pub = node_handle.advertise<geometry_msgs::PoseStamped>("/debug/data",10);
  ros::Publisher Debug_pub1 = node_handle.advertise<geometry_msgs::PoseStamped>("/debug/data1",10);
  geometry_msgs::PoseStamped debug_data,debug_data1;

  while(ros::ok())
  {

    int len=recv(client_sockfd,recv_buf,BUFSIZ,0);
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

    Matrix3d M1_rotation = q1.toRotationMatrix();
    Matrix3d M2_rotation = q2.toRotationMatrix();
//    Vector3d M1_rpy = M1_rotation.eulerAngles(0,1,2);
//    debug_data.header.stamp = ros::Time::now();
//    debug_data.pose.position.x =p1[0];
//    debug_data.pose.position.y =p1[1];
//    debug_data.pose.position.z =p1[2];
//    debug_data.pose.orientation.w =M1_rpy[0];
//    debug_data.pose.orientation.x =M1_rpy[1];
//    debug_data.pose.orientation.y =M1_rpy[2];
//    Debug_pub.publish(debug_data);
//    Vector3d M2_rpy = M2_rotation.eulerAngles(0,1,2);
//    debug_data1.header.stamp = ros::Time::now();
//    debug_data1.pose.position.x =p2[0];
//    debug_data1.pose.position.y =p2[1];
//    debug_data1.pose.position.z =p2[2];
//    debug_data1.pose.orientation.w =M2_rpy[0];
//    debug_data1.pose.orientation.x =M2_rpy[1];
//    debug_data1.pose.orientation.y =M2_rpy[2];
//    Debug_pub1.publish(debug_data1);

    //macro
    cout<<"p1"<<p1.transpose()<<endl;
    cout<<"p2"<<p2.transpose()<<endl;

    cout<<"M1_rotation"<<M1_rotation<<endl;
    cout<<"M2_rotation"<<M2_rotation<<endl;

    Matrix4d Marker1=MatrixXd::Identity(4, 4);
    Matrix4d Marker2=MatrixXd::Identity(4, 4);
    Marker1.block(0,0,3,3) = M1_rotation;
    Marker1.block(0,3,3,1) = p1;
    Marker2.block(0,0,3,3) = M2_rotation;
    Marker2.block(0,3,3,1) = p2;
    Matrix4d B2Cam = calibration_base2cam(Marker2);
    cout<<"B2Cam"<<B2Cam<<endl;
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




    AngleAxisd roll(AngleAxisd(0,Vector3d::UnitX()));
    AngleAxisd pitch(AngleAxisd(-pi/2,Vector3d::UnitY()));
    AngleAxisd yaw(AngleAxisd(-pi/2,Vector3d::UnitZ()));
    Matrix3d Base2MRIR=roll.matrix() *pitch.matrix() * yaw.matrix();
    Matrix4d Base2MRI = MatrixXd::Identity(4, 4);
    Base2MRI.block<3,1>(0,3) << -92*0.001, 50*0.001, -67*0.001;
    Base2MRI.block(0,0,3,3) = Base2MRIR;


    Matrix4d parallel_pose = parallel_pose_calculate(Marker1, Marker2);
    Matrix3d parallel_pose_rotation = parallel_pose.block(0,0,3,3);

    Matrix4d needle_pose = needle_pose_calculate(Marker1);
    Matrix4d needle_pose_Base = B2Cam*needle_pose;
    cout<<"needle_pose_Base"<<needle_pose_Base<<endl;

    Matrix4d Target_pose_Base = Base2MRI*Target_pose;
    cout<<"Target_pose_Base"<<Target_pose_Base<<endl;


    Matrix4d needle2target = MatrixXd::Identity(4, 4);
    needle2target.block<3,1>(0,3) << 0, 0, -90*0.001;
    needle_pose_Base  = needle_pose_Base*needle2target;
    cout<<"needle2target"<<needle_pose_Base<<endl;

    ros::spinOnce();
    loop_rate.sleep();
  }
  close(client_sockfd);

}
