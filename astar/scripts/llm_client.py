# -*- coding: utf-8 -*-
import requests
import base64
import json
import re
import cv2

class LLMClient:
    def __init__(self, api_key):
        self.api_key = api_key
        self.url = "https://dashscope.aliyuncs.com/compatible-mode/v1/chat/completions"
        self.headers = {
            "Content-Type": "application/json", 
            "Authorization": f"Bearer {self.api_key}"
        }

    def get_intent(self, prompt, known_locations=None):
        """意图路由：带有动态菜单的语义归一化"""
        
        # 将传入的列表变成字符串，例如：['厨房', '左边房间', '客厅']
        locations_str = str(known_locations) if known_locations else "[]"
        
        system_prompt = f"""
        你是一个机器人的语义路由中枢。请解析指令并严格输出 JSON。
        intent 类型只能是：'direct_control', 'navigate_topo', 'visual_search', 'scene_understand'。
        
        【规则1：直接控制】：intent 为 'direct_control' 时，target 必须只能是 'forward', 'backward', 'turn_left', 'turn_right'。
        【规则2：拓扑导航（核心）】：当用户要求前往某个地点时，你必须根据语义，将其目标地点归一化为以下标准列表中的一项：
        {locations_str}
        例如：列表里只有"左边房间"，即使用户说"去左侧屋子"或"go to the left room"，你也必须输出 target: "左边房间"。
        
        【规则3：未知道路降级】：如果用户要求去的地方（比如'阳台'、'找水杯'）在上述列表里完全匹配不上任何语义，请强行将 intent 改为 'visual_search'，让视觉大模型去接管寻找。

        输出如 {{"intent": "navigate_topo", "target": "左边房间", "value": null}}。
        """
        
        payload = {
            "model": "qwen-turbo", 
            "messages": [{"role": "system", "content": system_prompt}, {"role": "user", "content": prompt}],
            "temperature": 0.1 # 保持极低温度，确保输出稳定
        }
        
        try:
            res = requests.post(self.url, headers=self.headers, json=payload, timeout=5)
            if res.status_code != 200:
                print(f"❌ API 拒绝访问，状态码: {res.status_code}")
                return None
            reply = res.json()['choices'][0]['message']['content']
            match = re.search(r'\{.*\}', reply, re.DOTALL)
            return json.loads(match.group(0)) if match else None
        except Exception as e:
            print(f"\n🚨 路由请求发生错误: {str(e)}\n")
            return None

    def get_target_pixel(self, prompt, image_np):
        """视觉目标检测：返回像素 (u, v)"""
        image_bgr = cv2.cvtColor(image_np, cv2.COLOR_RGB2BGR)
        _, buffer = cv2.imencode('.jpg', image_bgr)
        img_b64 = base64.b64encode(buffer).decode('utf-8')
        system_prompt = "寻找图中请求物体，严格以 JSON 输出 {\"u\": 320, \"v\": 240}。没找到返回 {\"u\": -1, \"v\": -1}。"
        payload = {
            "model": "qwen-vl-max",
            "messages": [
                {"role": "system", "content": system_prompt},
                {"role": "user", "content": [{"type": "text", "text": prompt}, {"type": "image_url", "image_url": {"url": "data:image/jpeg;base64," + img_b64}}]}
            ],
            "temperature": 0.01
        }
        try:
            res = requests.post(self.url, headers=self.headers, json=payload, timeout=15)
            reply = res.json()['choices'][0]['message']['content']
            match = re.search(r'[\'"]?u[\'"]?\s*:\s*(-?\d+)\s*,\s*[\'"]?v[\'"]?\s*:\s*(-?\d+)', reply)
            return (int(match.group(1)), int(match.group(2))) if match else (None, None)
        except Exception:
            return None, None

    def get_scene_description(self, prompt, image_np):
        """场景问答：返回自然语言描述"""
        image_bgr = cv2.cvtColor(image_np, cv2.COLOR_RGB2BGR)
        _, buffer = cv2.imencode('.jpg', image_bgr)
        img_b64 = base64.b64encode(buffer).decode('utf-8')
        system_prompt = "你是一个机器人视觉大脑。请简洁自然地描述你看到的场景，特别指出显著的物体（球、沙发等）。"
        payload = {
            "model": "qwen-vl-max",
            "messages": [
                {"role": "system", "content": system_prompt},
                {"role": "user", "content": [{"type": "text", "text": prompt}, {"type": "image_url", "image_url": {"url": "data:image/jpeg;base64," + img_b64}}]}
            ],
            "temperature": 0.5
        }
        try:
            res = requests.post(self.url, headers=self.headers, json=payload, timeout=15)
            return res.json()['choices'][0]['message']['content']
        except Exception:
            return None
