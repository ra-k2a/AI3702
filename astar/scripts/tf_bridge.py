#!/usr/bin/env python
# -*- coding: utf-8 -*-
# 注意：这个脚本必须用系统默认的 Python 2 运行！

import rospy
import tf
from geometry_msgs.msg import PoseStamped

class TFBridge:
    def __init__(self):
        rospy.init_node('tf_bridge_node', anonymous=True)
        self.listener = tf.TransformListener()
        
        # 发布给你的 C++ A* 算法
        self.pub = rospy.Publisher("/move_base_simple/goal", PoseStamped, queue_size=1)
        
        # 订阅 Python 3 大脑算出来的局部坐标
        rospy.Subscriber("/semantic/local_target", PoseStamped, self.callback)
        rospy.loginfo("TF 桥接节点启动完毕！等待接收局部坐标进行转换...")

    def callback(self, msg):
        try:
            # 等待从 相机帧 到 map 帧的变换
            self.listener.waitForTransform("map", msg.header.frame_id, rospy.Time(0), rospy.Duration(3.0))
            
            # 执行神圣的转换
            map_pose = self.listener.transformPose("map", msg)
            
            # 发送给 C++
            self.pub.publish(map_pose)
            rospy.loginfo("TF 转换成功！已向 C++ 节点发送全局坐标: X=%.2f, Y=%.2f", 
                          map_pose.pose.position.x, map_pose.pose.position.y)
                          
        except Exception as e:
            rospy.logerr("TF 转换失败: %s", str(e))

if __name__ == '__main__':
    try:
        TFBridge()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
