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
int dynamixel_limit(int Binary,int number)
{
  if(number == 1)
  {
    if(Binary > 12500)
      Binary = 12500;
    if(Binary < -500)
      Binary = -500;
  }
  else if( number == 2)
  {
    if(Binary > 8000)
      Binary = 8000;
    if(Binary < -5000)
      Binary = -5000;
  }
  else if( number == 3)
  {
    if(Binary > 7000)
      Binary = 7000;
    if(Binary < -6000)
      Binary = -6000;
  }
  return Binary;
}
int main(int argc, char** argv)
{
  ros::init(argc, argv, "dynamixel_teleoperation");
  ros::NodeHandle node_handle;
  ros::Rate loop_rate(30);

  Vector3d p1,p2;
  Quaterniond q1,q2;
  int initial_valu1=6000;
  int initial_valu2=1500;
  int initial_valu3=500;

//  Matrix4d T;
//  T<<    1.0000  , -0.0000  ,  0.0000 ,   0.0000,
//         -0.0000  ,  0.9905   , 0.1376 ,  11.9029,
//         -0.0000 ,  -0.1376  ,  0.9905  , 84.8134,
//               0   ,      0     ,    0  ,  1.0000;
//  Eigen::VectorXd Er(6);
//  Er << 0,0,0.1,0,0,0;
//  Er= Jac_Velocity_calculation(T, Er);

  //从客户端接受消息
  char recv_buf[BUFSIZ];//数据接收缓冲区
  int client_sockfd = tcp_socket("192.168.153.1",5257);

  dynamixel_workbench_msgs::DynamixelCommand Dynamixel_msg1,Dynamixel_msg2,Dynamixel_msg3;
  ros::ServiceClient DynamixelClient = node_handle.serviceClient<dynamixel_workbench_msgs::DynamixelCommand >("/dynamixel_workbench/dynamixel_command");

  Dynamixel_msg1.request.command =' ';
  Dynamixel_msg1.request.id = 1;
  Dynamixel_msg1.request.addr_name ="Goal_Position";
  Dynamixel_msg1.request.value = 6000;//正转为负方向

  Dynamixel_msg2.request.command =' ';
  Dynamixel_msg2.request.id = 2;
  Dynamixel_msg2.request.addr_name ="Goal_Position";
  Dynamixel_msg2.request.value = 1500;//正转为正方向

  Dynamixel_msg3.request.command =' ';
  Dynamixel_msg3.request.id = 3;
  Dynamixel_msg3.request.addr_name ="Goal_Position";
  Dynamixel_msg3.request.value = 500;//正转为负方向

  DynamixelClient.call(Dynamixel_msg1);
  DynamixelClient.call(Dynamixel_msg2);
  DynamixelClient.call(Dynamixel_msg3);


  fstream f("/home/robotics/catkin_ws/src/dynamixel_teleoperation/data/b.txt");//创建一个fstream文件流对象
  vector<string> words; //创建一个vector<string>对象
  string line; //保存读入的每一行
  int k_line = 50;
  MatrixXd Ldeg(k_line,3);
  int number = 0;
  while(getline(f,line))//会自动把\n换行符去掉
  {
    vector<string> L_str = split(line,"\t");
    Vector3d L_V;
    L_V<<stod(L_str[0]),stod(L_str[1]),stod(L_str[2]);
    Ldeg.block(number,0,1,3) =L_V.transpose();
    number = number + 1;
  }
  cout<<"Ldeg:"<<Ldeg<<endl;

//  for(int i=1; i<k_line; i++)
//  {

  while(ros::ok())
  {
    int len=recv(client_sockfd,recv_buf,BUFSIZ,0);
    if(len > 0){
      recv_buf[len]='\0';
      cout<<"Received："<<recv_buf<<" ，Info Length："<<len<<endl;}
      vector<string> pose_id = split(recv_buf,";");
      vector<string> pose_id_0, pose_id_1;
    if(pose_id.size()>1){
       pose_id_0= split(pose_id[0]," ");
       pose_id_1 = split(pose_id[1]," ");
    }
    else
      continue;

    p1[0]=stod(pose_id_0[2]);p1[1]=stod(pose_id_0[3]);p1[2]=stod(pose_id_0[4]);
    q1.w()= stod(pose_id_0[5]);
    q1.x()= stod(pose_id_0[6]);
    q1.y()= stod(pose_id_0[7]);
    q1.z()= stod(pose_id_0[8]); //1695

    p2[0]=stod(pose_id_1[2]);p2[1]=stod(pose_id_1[3]);p2[2]=stod(pose_id_1[4]);
    q2.w()= stod(pose_id_1[5]);
    q2.x()= stod(pose_id_1[6]);
    q2.y()= stod(pose_id_1[7]);
    q2.z()= stod(pose_id_1[8]);//38505
    cout<<"p1"<<p1.transpose()<<endl;
    cout<<"p2"<<p2.transpose()<<endl;
//    Matrix4d Marker1,Marker2;
//    Marker1.block(0,0,3,3) = q1.toRotationMatrix();
//    Marker1.block(0,3,3,1) = p1;
//    Marker2.block(0,0,3,3) = q2.toRotationMatrix();
//    Marker2.block(0,3,3,1) = p2;
//    Matrix4d T_relative = Marker1.inverse()*Marker2;
//    Vector3d L = parallel_inverse(T_relative);
//    Vector3d dL = Ldeg - L;
    //inverse calculation
//    Vector3d rpy = q1.toRotationMatrix().eulerAngles(0,1,2);
//    VectorXd P(6);
//    P<< p1[0],p1[1],p1[2],rpy[0],rpy[1],rpy[2];
//    VectorXd Er(6);
//    Er = Pdeg - P;
//    if(Er.head(3).norm()>0.0005 || Er.tail(3).norm()>0.01)
//    {
//        Vector3d dL = Jac_calculation(Marker1, Er);
//        L = L+dL;
//    }
    //
//    Vector3d initial_L(84.8,84.8,84.8);
//    Vector3d Cur_L(Ldeg(i,0),Ldeg(i,1),Ldeg(i,2));
//    Vector3d dL = Cur_L - initial_L;
//    double lanmuda = 1024;
//    Dynamixel_msg1.request.value = initial_valu1 + dL[0]*lanmuda;
//    Dynamixel_msg2.request.value = initial_valu2 + dL[1]*lanmuda;
//    Dynamixel_msg3.request.value = initial_valu3 + dL[2]*lanmuda;

//    Dynamixel_msg1.request.value = dynamixel_limit(Dynamixel_msg1.request.value, 1);
//    Dynamixel_msg2.request.value = dynamixel_limit(Dynamixel_msg2.request.value, 2);
//    Dynamixel_msg3.request.value = dynamixel_limit(Dynamixel_msg3.request.value, 3);

//    DynamixelClient.call(Dynamixel_msg1);
//    DynamixelClient.call(Dynamixel_msg2);
//    DynamixelClient.call(Dynamixel_msg3);
//    if(i==1) sleep(3);
    loop_rate.sleep();
//    cout<<"Ldeg:"<<i<<esndl;
  }
//  sleep(3);
//  Dynamixel_msg1.request.value = 6000;
//  Dynamixel_msg2.request.value = 1500;
//  Dynamixel_msg3.request.value = 500;
//  DynamixelClient.call(Dynamixel_msg1);
//  DynamixelClient.call(Dynamixel_msg2);
//  DynamixelClient.call(Dynamixel_msg3);

}
