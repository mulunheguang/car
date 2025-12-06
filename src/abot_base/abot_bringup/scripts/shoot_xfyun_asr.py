#!/usr/bin/env python2
# -*- coding: utf-8 -*-

import os
import time
import json
import base64
import hmac
import hashlib
import datetime
import urllib
import websocket
import subprocess
import rospy
import sys

reload(sys)
sys.setdefaultencoding('utf-8')
from std_msgs.msg import String


class ShootXfyunASR:
    def __init__(self, app_id, api_key, api_secret):
        self.app_id = app_id
        self.api_key = api_key
        self.api_secret = api_secret

    def get_auth_url(self, host, path):
        # 用URL参数方式构建认证，不用header方式
        now = datetime.datetime.utcnow()
        date = now.strftime('%a, %d %b %Y %H:%M:%S GMT')

        # 拼接签名原文字符串
        signature_origin = "host: {}\ndate: {}\nGET {} HTTP/1.1".format(host, date, path)

        # HMAC-SHA256加密
        signature_sha = hmac.new(self.api_secret,
                                 signature_origin,
                                 digestmod=hashlib.sha256).digest()

        # Base64编码签名
        signature_sha_base64 = base64.b64encode(signature_sha)

        # 组装authorization
        authorization_origin = 'api_key="{}", algorithm="hmac-sha256", headers="host date request-line", signature="{}"'.format(
            self.api_key, signature_sha_base64)

        # Base64编码authorization
        authorization = base64.b64encode(authorization_origin)

        # 构建URL
        url = 'wss://{}{}?authorization={}&date={}&host={}'.format(host, path, urllib.quote(authorization),
                                                                   urllib.quote(date), host)
        return url

    def recognize_start_command(self):
        """识别比赛开始命令"""
        # 确保没有音频输出后再录音（防止录到TTS语音）
        rospy.sleep(1)

        # 录制音频
        audio_file = self.record_audio()

        # 构建URL
        host = 'iat-api.xfyun.cn'
        path = '/v2/iat'
        url = self.get_auth_url(host, path)

        # 连接参数
        params = {
            "common": {"app_id": self.app_id},
            "business": {
                "language": "zh_cn",
                "domain": "iat",
                "accent": "mandarin"
            },
            "data": {
                "status": 0,
                "format": "audio/L16;rate=16000",
                "encoding": "raw"
            }
        }

        try:
            # 建立连接
            ws = websocket.create_connection(url)

            # 读取音频
            with open(audio_file, 'rb') as f:
                audio_data = f.read()

            # 分帧发送
            frame_size = 1280
            for i in range(0, len(audio_data), frame_size):
                frames = audio_data[i:i + frame_size]

                # 设置帧状态
                status = 0 if i == 0 else (2 if i + frame_size >= len(audio_data) else 1)
                params["data"]["status"] = status
                params["data"]["audio"] = base64.b64encode(frames)

                # 发送
                ws.send(json.dumps(params))
                time.sleep(0.04)

            # 接收结果
            result = ""
            while True:
                response = ws.recv()
                print("收到响应...")
                resp_dict = json.loads(response)

                if resp_dict["code"] != 0:
                    print("识别失败: {}".format(resp_dict))
                    return False

                # 处理结果
                if "data" in resp_dict and "result" in resp_dict["data"]:
                    if "ws" in resp_dict["data"]["result"]:
                        for word in resp_dict["data"]["result"]["ws"]:
                            for cw in word["cw"]:
                                result += cw["w"]

                # 结束判断
                if resp_dict["data"]["status"] == 2:
                    break

            ws.close()

            # 解析开始命令
            return self.parse_start_command(result)

        except Exception as e:
            print("识别出错: {}".format(e))
            return False

    def recognize_target_command(self):
        """识别标靶命令"""
        # 确保没有音频输出后再录音（防止录到TTS语音）
        rospy.sleep(1)

        # 录制音频
        audio_file = self.record_audio()

        # 构建URL
        host = 'iat-api.xfyun.cn'
        path = '/v2/iat'
        url = self.get_auth_url(host, path)

        # 连接参数
        params = {
            "common": {"app_id": self.app_id},
            "business": {
                "language": "zh_cn",
                "domain": "iat",
                "accent": "mandarin"
            },
            "data": {
                "status": 0,
                "format": "audio/L16;rate=16000",
                "encoding": "raw"
            }
        }

        try:
            # 建立连接
            ws = websocket.create_connection(url)

            # 读取音频
            with open(audio_file, 'rb') as f:
                audio_data = f.read()

            # 分帧发送
            frame_size = 1280
            for i in range(0, len(audio_data), frame_size):
                frames = audio_data[i:i + frame_size]

                # 设置帧状态
                status = 0 if i == 0 else (2 if i + frame_size >= len(audio_data) else 1)
                params["data"]["status"] = status
                params["data"]["audio"] = base64.b64encode(frames)

                # 发送
                ws.send(json.dumps(params))
                time.sleep(0.04)

            # 接收结果
            result = ""
            while True:
                response = ws.recv()
                print("收到响应...")
                resp_dict = json.loads(response)

                if resp_dict["code"] != 0:
                    print("识别失败: {}".format(resp_dict))
                    return None, None

                # 处理结果
                if "data" in resp_dict and "result" in resp_dict["data"]:
                    if "ws" in resp_dict["data"]["result"]:
                        for word in resp_dict["data"]["result"]["ws"]:
                            for cw in word["cw"]:
                                result += cw["w"]

                # 结束判断
                if resp_dict["data"]["status"] == 2:
                    break

            ws.close()

            # 解析标靶命令
            return self.parse_target_command(result)

        except Exception as e:
            print("识别出错: {}".format(e))
            return None, None

    def record_audio(self, duration=4):
        temp_file = "/tmp/shoot_command.wav"
        print("准备录音...")
        cmd = "rec -r 16000 -c 1 -b 16 {} trim 0 {}".format(temp_file, duration)
        subprocess.call(cmd, shell=True)
        print("录音完成")
        return temp_file

    def parse_start_command(self, text):
        """解析开始命令"""
        print("识别结果: {}".format(text))

        # 检查是否包含开始相关的词汇
        start_keywords = ["比赛开始", "开始比赛", "开始", "比赛", "启动"]

        for keyword in start_keywords:
            if keyword in text:
                print("识别到开始命令: {}".format(keyword))
                return True

        print("未识别到开始命令")
        return False

    def parse_target_command(self, text):
        """解析标靶命令 - 支持智能匹配"""
        print("识别结果: {}".format(text))

        # 数字映射
        number_map = {
            "一": 1, "二": 2, "三": 3, "四": 4, "五": 5,
            "六": 6, "七": 7, "八": 8, "九": 9,
            "1": 1, "2": 2, "3": 3, "4": 4, "5": 5,
            "6": 6, "7": 7, "8": 8, "9": 9,
            "１": 1, "２": 2, "３": 3, "４": 4, "５": 5,
            "６": 6, "７": 7, "８": 8, "９": 9
        }

        # 提取所有数字
        numbers = []
        for char in text:
            if char in number_map:
                numbers.append(number_map[char])

        # 去重并排序
        numbers = sorted(list(set(numbers)))
        print("提取到的数字: {}".format(numbers))

        rotating_target = None
        moving_target = None

        # 方法1: 关键词匹配 (优先级最高)
        rotating_keywords = ["旋转靶", "旋转", "转靶"]
        moving_keywords = ["移动靶", "移动", "动靶"]

        for keyword in rotating_keywords:
            if keyword in text:
                # 在关键词后寻找数字
                start_pos = text.find(keyword) + len(keyword)
                for i in range(start_pos, min(start_pos + 5, len(text))):
                    char = text[i]
                    if char in number_map:
                        rotating_target = number_map[char]
                        print("通过关键词识别到旋转靶: {}号".format(rotating_target))
                        break

        for keyword in moving_keywords:
            if keyword in text:
                # 在关键词后寻找数字
                start_pos = text.find(keyword) + len(keyword)
                for i in range(start_pos, min(start_pos + 5, len(text))):
                    char = text[i]
                    if char in number_map:
                        moving_target = number_map[char]
                        print("通过关键词识别到移动靶: {}号".format(moving_target))
                        break

        # 方法2: 智能匹配 - 如果没有关键词，根据数字范围自动分配
        if (rotating_target is None or moving_target is None) and len(numbers) >= 2:
            print("使用智能匹配模式...")

            # 分离旋转靶(1-5)和移动靶(6-8)范围的数字
            rotating_candidates = [n for n in numbers if 1 <= n <= 5]
            moving_candidates = [n for n in numbers if 6 <= n <= 8]

            # 如果有对应范围的数字，优先使用
            if rotating_target is None and rotating_candidates:
                rotating_target = rotating_candidates[0]
                print("智能匹配旋转靶: {}号 (范围1-5)".format(rotating_target))

            if moving_target is None and moving_candidates:
                moving_target = moving_candidates[0]
                print("智能匹配移动靶: {}号 (范围6-8)".format(moving_target))

            # 如果还没有完整匹配，按顺序分配
            if (rotating_target is None or moving_target is None) and len(numbers) >= 2:
                available_numbers = [n for n in numbers if n not in [rotating_target, moving_target]]

                if rotating_target is None and available_numbers:
                    rotating_target = available_numbers[0]
                    print("按顺序分配旋转靶: {}号".format(rotating_target))
                    available_numbers.remove(rotating_target)

                if moving_target is None and available_numbers:
                    moving_target = available_numbers[0]
                    print("按顺序分配移动靶: {}号".format(moving_target))

        # 方法3: 如果只有一个数字，尝试智能判断
        elif len(numbers) == 1:
            num = numbers[0]
            if 1 <= num <= 5:
                rotating_target = num
                print("单数字智能匹配旋转靶: {}号".format(num))
            elif 6 <= num <= 8:
                moving_target = num
                print("单数字智能匹配移动靶: {}号".format(num))

        print("最终结果: 旋转靶={}, 移动靶={}".format(rotating_target, moving_target))
        return rotating_target, moving_target
