#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
import numpy as np
import time
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PoseStamped, Twist
from std_msgs.msg import String

from config import DASHSCOPE_API_KEY, ROOM_MEMORY
from llm_client import LLMClient

class SemanticBrainNode:
    def __init__(self):
        rospy.init_node('semantic_brain_node', anonymous=True)
        
        if not DASHSCOPE_API_KEY:
            rospy.logerr("未设置 DASHSCOPE_API_KEY 环境变量！")
            exit(1)
            
        self.llm = LLMClient(DASHSCOPE_API_KEY)
        self.latest_rgb = None
        self.latest_depth = None
        self.camera_info = None
        
        # 订阅
        rospy.Subscriber("/camera/rgb/image_raw", Image, self.rgb_cb)
        rospy.Subscriber("/camera/depth/image_raw", Image, self.depth_cb)
        rospy.Subscriber("/camera/rgb/camera_info", CameraInfo, self.cam_info_cb)
        rospy.Subscriber("/semantic_prompt", String, self.prompt_cb)
        
        # 发布
        self.cmd_vel_pub = rospy.Publisher("/cmd_vel", Twist, queue_size=1)
        # 全局坐标直接发给 move_base
        self.global_nav_pub = rospy.Publisher("/move_base_simple/goal", PoseStamped, queue_size=1)
        # 局部相机坐标发给 tf_bridge，由 tf_bridge 转换后再发给 move_base
        self.local_target_pub = rospy.Publisher("/semantic/local_target", PoseStamped, queue_size=1)
        
        rospy.loginfo("🧠 模块化具身智能大脑启动就绪！等待指令...")

    def rgb_cb(self, msg): self.latest_rgb = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, -1)
    def depth_cb(self, msg): self.latest_depth = np.frombuffer(msg.data, dtype=np.float32).reshape(msg.height, msg.width)
    def cam_info_cb(self, msg): self.camera_info = msg

    def prompt_cb(self, msg):
        prompt = msg.data
        rospy.loginfo("💬 收到指令: %s", prompt)
        
        if "停" in prompt:
            self.cmd_vel_pub.publish(Twist())
            return

        available_rooms = list(ROOM_MEMORY.keys())
        intent_data = self.llm.get_intent(prompt, known_locations=available_rooms)
        if not intent_data: return
        
        intent, target, value = intent_data.get("intent"), intent_data.get("target"), intent_data.get("value")
        rospy.loginfo("🎯 路由: [%s], 目标: [%s]", intent, target)

        if intent == "direct_control":
            self.execute_kinematics(target, value)
            
        elif intent == "navigate_topo":
            if target in ROOM_MEMORY:
                x, y = ROOM_MEMORY[target]
                rospy.loginfo("🗺️ 发送全局坐标至 /move_base_simple/goal")
                self.publish_pose(self.global_nav_pub, "map", x, y, 0.0)
            else:
                rospy.logwarn("❓ 未知地点: %s", target)
                
        elif intent == "visual_search":
            self.execute_visual_servoing(prompt) # 传全句给大模型
            
        elif intent == "scene_understand":
            desc = self.llm.get_scene_description(prompt, self.latest_rgb)
            if desc: rospy.loginfo("🤖 场景描述：\n%s", desc)

    def execute_kinematics(self, action, value):
        t = Twist()
        dur = 1.0
        if action == "forward": t.linear.x = 0.3
        elif action == "backward": t.linear.x = -0.3
        elif action == "turn_left": t.angular.z = 1.5
        elif action == "turn_right": t.angular.z = -1.5
        else:
            rospy.logwarn("⚠️ 未识别的具体动作: %s", action)
            return
        
        #self.cmd_vel_pub.publish(t)
        #time.sleep(dur) # TODO: 以后换成 Odom 闭环
        #self.cmd_vel_pub.publish(Twist())

        rospy.loginfo("🚀 开始底层控制: %s, 将持续 %.1f 秒", action, dur)

        # 核心修复：以 10Hz 的频率连续发布指令，避免底盘超时停机
        rate = rospy.Rate(10)
        start_time = rospy.Time.now()
        
        # 确保仿真时间有效（防止刚启动时 Time.now() 为 0）
        while start_time.to_sec() == 0:
            start_time = rospy.Time.now()
            rospy.sleep(0.1)

        while (rospy.Time.now() - start_time).to_sec() < dur:
            if rospy.is_shutdown():
                break
            self.cmd_vel_pub.publish(t)
            rate.sleep() # 休眠 0.1 秒

        # 循环结束，发送 0 速度刹车
        #self.cmd_vel_pub.publish(Twist())
        #rospy.loginfo("🛑 动作执行完毕，已刹车")

    def execute_visual_servoing(self, prompt):
        if self.latest_rgb is None or self.camera_info is None: return
        u, v = self.llm.get_target_pixel(prompt, self.latest_rgb)
        if u is None or u == -1: 
            rospy.logwarn("👁️ 未发现目标")
            return
            
        # 深度提取 (精简版)
        patch = self.latest_depth[max(0, v-10):v+11, max(0, u-10):u+11]
        valid = patch[~np.isnan(patch) & ~np.isinf(patch)]
        valid = valid[(valid > 0.1) & (valid < 10.0)]
        if len(valid) == 0: return
        
        z_raw = float(np.median(valid))
        fx, fy = self.camera_info.K[0], self.camera_info.K[4]
        cx, cy = self.camera_info.K[2], self.camera_info.K[5]
        
        # 算出物体中心的真实 3D 坐标
        x_obj = (u - cx) * z_raw / fx
        y_obj = (v - cy) * z_raw / fy
        
        # 防撞与方位偏移补偿
        safe_dist = 0.8 # 设定安全停车距离为 0.8 米
        
        # 如果距离过近且未指定绕行，直接拦截
        if z_raw <= safe_dist and not any(k in prompt for k in ["左", "右", "后"]):
            rospy.logwarn("已经非常靠近目标前方，无需移动！")
            return
            
        # 按比例将坐标点沿着视线拉近
        ratio = (z_raw - 2*safe_dist) / z_raw if z_raw > safe_dist else 0.0
        x_c = x_obj * ratio
        y_c = y_obj * ratio
        z_c = z_raw * ratio        
        
        #  camera_link 转 base_footprint
        # 相机的深度 Z 变成小车底盘的正前方 X，相机的右侧 X 变成小车底盘的左侧 -Y
        base_x = z_c
        base_y = -x_c
        base_z = 0.0
        
        # 叠加自然语言的侧向偏移指令
        if "左" in prompt:
            base_y += safe_dist
            rospy.loginfo("🧭 方位解析: [左侧] -> 执行侧向平移")
        elif "右" in prompt:
            base_y -= safe_dist
            rospy.loginfo("🧭 方位解析: [右侧] -> 执行侧向平移")
        elif "后" in prompt:
            base_x += safe_dist
            rospy.loginfo("🧭 方位解析: [后方] -> 执行绕后规避")
        
            
        rospy.loginfo("🚀 视觉解算完毕！发送 [base_footprint] 局部平面前方坐标至 tf_bridge")
        
        # 发布最终坐标
        self.publish_pose(self.local_target_pub, "base_footprint", base_x, base_y, base_z)

    def publish_pose(self, publisher, frame_id, x, y, z):
        pose = PoseStamped()
        pose.header.frame_id = frame_id
        pose.header.stamp = rospy.Time(0)
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = z
        pose.pose.orientation.w = 1.0
        publisher.publish(pose)

if __name__ == '__main__':
    SemanticBrainNode()
    rospy.spin()
