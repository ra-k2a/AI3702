#include "ros/ros.h"
#include "std_msgs/String.h"
#include "std_msgs/Float64MultiArray.h"
#include "parallel_kinematics.h"

int main(int argc, char **argv)
{
  ros::init(argc, argv, "thumb_publisher");
  ros::NodeHandle nh;

//  ros::Publisher chatter_pub = nh.advertise<std_msgs::String>("chatter", 1000);
  ros::Publisher pub = nh.advertise<std_msgs::Float64MultiArray>("thumb_control_signal",1);
  std_msgs::Float64MultiArray pose_msg;
  pose_msg.data.resize(2); // 这个是设置data大小的
  pose_msg.data[0]=2;
  pose_msg.data[1]=1;
//  pub.publish(pose_msg);

  ros::Rate loop_rate(1);
//  pub.publish(pose_msg);
//  ros::spinOnce();
  ros::Duration(1).sleep();
  int cnt = 0;
  while (ros::ok() && cnt < 10)
  {
    pub.publish(pose_msg);
    ros::spinOnce();
    loop_rate.sleep();
    cnt++;

    std::cout << cnt << std::endl;
  }
  return 0;
}
