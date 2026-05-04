#include<math.h>
#include<cstring>
#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <fstream>
#include <iomanip>
#include <std_msgs/Float64MultiArray.h>
#include "socket.h"
#include "parallel_kinematics.h"

using namespace Eigen;
using namespace std;
double pi = 3.14159;

int main(int argc, char** argv)
{
  ros::init(argc, argv, "parallel_control_macro");
  ros::NodeHandle node_handle;
  ros::Rate loop_rate(1);

  Vector3d p1,p2;
  Quaterniond q1,q2;

  //从客户端接受消息
  char recv_buf[BUFSIZ];//数据接收缓冲区
  int client_sockfd = tcp_socket("192.168.59.1",5257);

  ros::Publisher Debug_pub = node_handle.advertise<geometry_msgs::PoseStamped>("/debug/data",10);
  ros::Publisher Debug_pub1 = node_handle.advertise<geometry_msgs::PoseStamped>("/debug/data1",10);
  ros::Publisher Macro_motion_pub = node_handle.advertise<std_msgs::Float64MultiArray>("/thumb_control_signal",10);

  geometry_msgs::PoseStamped debug_data,debug_data1;
  std_msgs::Float64MultiArray macro_msg;

  while(ros::ok())
  {

    int len=recv(client_sockfd,recv_buf,BUFSIZ,0);
    if(len > 0){
      recv_buf[len]='\0';
       cout<<"Received："<<recv_buf<<" ，Info Length："<<len<<endl;
    }
    cout<<"test"<<endl;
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

    //robot base to camera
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



    Matrix4d Marker1=MatrixXd::Identity(4, 4); //motion platform marker
    Matrix4d Marker2=MatrixXd::Identity(4, 4); //fixed platform marker
    Marker1.block(0,0,3,3) = q1.toRotationMatrix(); //base is the frame of parallel
    Marker1.block(0,3,3,1) = p1;
    Marker2.block(0,0,3,3) = q2.toRotationMatrix();//Base is the frame of robot
    Marker2.block(0,3,3,1) = p2;

    Matrix4d parallel_pose = parallel_pose_calculate(Marker1, Marker2);
    Matrix4d base_pose = base_pose_calculate(Marker2);
    base_pose = B2Cam*base_pose;

    Matrix3d base_pose_rotation = base_pose.block(0,0,3,3);
    Vector3d B_base_pose_rpy = base_pose_rotation.eulerAngles(0,1,2);
    B_base_pose_rpy = transR2RPY(base_pose_rotation,"xyz");
    cout<<"base_pose_rpy:"<<B_base_pose_rpy.transpose()<<endl;

    Matrix4d base_pose_target = base_pose_calculate_from_targer(Target_pose, parallel_pose);
    Matrix4d Error_T = base_pose.inverse()*base_pose_target;
    Vector3d Error_P = Error_T.block(0,3,3,1);

    VectorXd dEP(6);//
    dEP<< Error_T(0,3),Error_T(1,3),0,0,0,0;

    double theta1 = atan2(base_pose(0,2),base_pose(2,2));
    double theta2 = asin(-base_pose(1,2));
    cout<<"theta1:"<<theta1<<"theta2:"<<theta2<<endl;
    MatrixXd J = Jac_Velocity_Calculation_Macro(theta1, theta2, dEP);

    cout<<"dEP"<<dEP.transpose()<<endl;
    MatrixXd JJT = J.transpose()*J;
    MatrixXd JJ=JJT.inverse()*J.transpose();
    Vector2d dtheta=JJ*dEP;

    if(abs(dEP[0])>0.002||abs(dEP[1])>0.002)
    {
      if(dtheta[0]>0.0001)
        dtheta[0] = 1;
      else if(dtheta[0]<-0.0001)
        dtheta[0] = -1;
    }
    if(abs(dEP[0])>0.002||abs(dEP[1])>0.002)
    {
      if(dtheta[1]>0.0001)
        dtheta[1] = 1;
      else if(dtheta[1]<-0.0001)
        dtheta[1] = -1;
    }
    vector<double> array_test={-dtheta[0],dtheta[1]};
    macro_msg.data = array_test;

    Macro_motion_pub.publish(macro_msg);
    cout<<"dtheta"<<dtheta.transpose()<<endl;

    ros::spinOnce();
    loop_rate.sleep();
  }
  close(client_sockfd);
}
