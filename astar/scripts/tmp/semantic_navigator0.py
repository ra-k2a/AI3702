#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
import requests
import base64
import json
import numpy as np
import os
import cv2

import tf2_ros
import tf2_geometry_msgs
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String

class SemanticNavigator:
    def __init__(self):
        rospy.init_node('semantic_navigator', anonymous=True)
        
        self.latest_rgb = None
        self.latest_depth = None
        self.camera_info = None
        
        # 初始化 TF2 Buffer 和 Listener
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        
        # 语义拓扑地图 (Semantic Memory)
        # 这里的坐标 (X, Y) 是基于 map 坐标系的，需要根据你建立的 map 进行校准
        self.room_memory = { 
            "厨房": (5.3, -1.8),
            "左边房间": (1.6, 3.6),
            "客厅": (0.3, -2.6),
            "下方左侧房间": (-4.3, 0.2),
            "下方右侧房间": (-6.0, -5.0)
        }
        
        rospy.Subscriber("/camera/rgb/image_raw", Image, self.rgb_callback)
        rospy.Subscriber("/camera/depth/image_raw", Image, self.depth_callback)
        rospy.Subscriber("/camera/rgb/camera_info", CameraInfo, self.camera_info_callback)
        rospy.Subscriber("/semantic_prompt", String, self.prompt_callback)
        
        # 直接发布给你自己写的 A* 算法
        self.target_pub = rospy.Publisher("move_base/NavfnROS/Astar/target", PoseStamped, queue_size=1)
        
        rospy.loginfo("语义导航节点已启动。当前已记录 %d 个房间航点。", len(self.room_memory))
        rospy.loginfo("等待 /semantic_prompt 话题的文本指令...")

    def rgb_callback(self, msg):
        self.latest_rgb = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, -1)

    def depth_callback(self, msg):
        self.latest_depth = np.frombuffer(msg.data, dtype=np.float32).reshape(msg.height, msg.width)

    def camera_info_callback(self, msg):
        self.camera_info = msg

    def prompt_callback(self, msg):
        prompt = msg.data
        rospy.loginfo("收到用户指令: %s", prompt)
        
        # ==========================================
        # 1. 记忆导航模式 (优先触发先验拓扑图)
        # ==========================================
        if "下方房间" in prompt and "左侧" not in prompt and "右侧" not in prompt:
            rospy.logwarn("🤖 发现歧义：存在两个下方房间！请指明是'下方左侧房间'还是'下方右侧房间'。")
            return

        matched_room = None
        sorted_rooms = sorted(self.room_memory.keys(), key=len, reverse=True)
        for room_name in sorted_rooms:
            if room_name in prompt:
                matched_room = room_name
                break

        if matched_room:
            coords = self.room_memory[matched_room]
            rospy.loginfo("🧠 匹配成功！正在前往 [%s] (坐标: %.1f, %.1f)", matched_room, coords[0], coords[1])
            self.publish_map_goal(coords[0], coords[1])
            return 

        # ==========================================
        # 2. 视觉伺服模式 (VLM 识别 + 深度图解算 + TF 变换)
        # ==========================================
        if self.latest_rgb is None or self.latest_depth is None or self.camera_info is None:
            rospy.logwarn("相机数据尚未就绪，请稍后重试！")
            return
            
        u, v = self.get_vlm_target(prompt)
        if u is None or v is None:
            return
            
        u, v = int(u), int(v)
        
        if u == -1 and v == -1:
            rospy.logwarn("👁️ 大模型报告：当前视野中没有看到相关物体！请尝试先让机器人前往对应房间。")
            return
            
        rospy.loginfo("大模型锁定目标像素: (u=%d, v=%d)", u, v)
            
        # 深度平滑提取
        window = 10
        v_min, v_max = max(0, v - window), min(self.latest_depth.shape[0], v + window + 1)
        u_min, u_max = max(0, u - window), min(self.latest_depth.shape[1], u + window + 1)
        patch = self.latest_depth[v_min:v_max, u_min:u_max]
        
        valid_mask = ~np.isnan(patch) & ~np.isinf(patch)
        clean_patch = patch[valid_mask]
        valid_depths = clean_patch[(clean_patch > 0.1) & (clean_patch < 10.0)]
        
        if len(valid_depths) == 0:
            rospy.logerr("获取到的像素点周围深度均无效！原因可能是目标超出量程。")
            return
            
        z_c = float(np.median(valid_depths))
        rospy.loginfo("视觉测距成功，目标距离: %.2f 米", z_c)
        
        # 相机内参反投影计算局部坐标
        fx = self.camera_info.K[0]
        fy = self.camera_info.K[4]
        cx = self.camera_info.K[2]
        cy = self.camera_info.K[5]
        
        x_c = (u - cx) * z_c / fx
        y_c = (v - cy) * z_c / fy
        
        target_pose_camera = PoseStamped()
        target_pose_camera.header.frame_id = self.camera_info.header.frame_id 
        target_pose_camera.header.stamp = rospy.Time(0)
        target_pose_camera.pose.position.x = x_c
        target_pose_camera.pose.position.y = y_c
        target_pose_camera.pose.position.z = z_c
        target_pose_camera.pose.orientation.w = 1.0
        
        # TF2 矩阵变换：从 Camera 系转到 Map 系
        try:
            transform = self.tf_buffer.lookup_transform("map", 
                                                        target_pose_camera.header.frame_id, 
                                                        rospy.Time(0), 
                                                        rospy.Duration(3.0))
            
            target_pose_map = tf2_geometry_msgs.do_transform_pose(target_pose_camera, transform)
            
            # 保持 Z 轴在地面
            target_pose_map.pose.position.z = 0.0
            
            self.target_pub.publish(target_pose_map)
            rospy.loginfo("🚀 TF 转换成功！已向 C++ A* 节点发送全局坐标: X=%.2f, Y=%.2f", 
                          target_pose_map.pose.position.x, target_pose_map.pose.position.y)
                          
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException) as e:
            rospy.logerr("TF 转换失败: %s", str(e))

    def publish_map_goal(self, x, y):
        target_pose = PoseStamped()
        target_pose.header.frame_id = "map"
        target_pose.header.stamp = rospy.Time.now()
        target_pose.pose.position.x = x
        target_pose.pose.position.y = y
        target_pose.pose.position.z = 0.0
        target_pose.pose.orientation.w = 1.0
        self.target_pub.publish(target_pose)

    def get_vlm_target(self, prompt):
        _, buffer = cv2.imencode('.jpg', self.latest_rgb)
        image_base64 = base64.b64encode(buffer).decode('utf-8')
        
        api_key = os.environ.get("DASHSCOPE_API_KEY")
        if not api_key:
            rospy.logerr("未找到 DASHSCOPE_API_KEY！请在终端中 export。")
            return None, None
            
        url = "https://dashscope.aliyuncs.com/compatible-mode/v1/chat/completions"
        headers = {
            "Content-Type": "application/json",
            "Authorization": "Bearer " + api_key
        }
        
        system_prompt = (
            "你是一个机器人视觉助手。请在图像中寻找用户请求的物体。"
            "如果找到了，请仅返回该物体中心点的像素坐标，严格以 JSON 格式输出，如 {\"u\": 320, \"v\": 240}。"
            "如果图像中【完全没有】该物体，请严格返回 {\"u\": -1, \"v\": -1}。"
            "不要有任何多余字符、解释或 Markdown 标记。"
        )
        
        payload = {
            "model": "qwen-vl-max",
            "messages": [
                {"role": "system", "content": system_prompt},
                {"role": "user", "content": [
                    {"type": "text", "text": prompt},
                    {"type": "image_url", "image_url": {"url": "data:image/jpeg;base64," + image_base64}}
                ]}
            ],
            "temperature": 0.01
        }
        
        try:
            rospy.loginfo("正在请求阿里云 Qwen-VL 大模型...")
            response = requests.post(url, headers=headers, json=payload, timeout=15)
            if response.status_code != 200:
                rospy.logerr("大模型请求失败: %s", response.text)
                return None, None
                
            reply = response.json()['choices'][0]['message']['content']
            clean_reply = reply.replace('```json', '').replace('```', '').strip()
            coords = json.loads(clean_reply)
            return coords['u'], coords['v']
            
        except Exception as e:
            rospy.logerr("解析异常: %s", str(e))
            return None, None

if __name__ == '__main__':
    try:
        SemanticNavigator()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
