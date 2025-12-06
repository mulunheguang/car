# -*- coding:utf-8 -*-
import rospy
from sensor_msgs.msg import Image
from cv_bridge import CvBridge, CvBridgeError
import base64
import requests
import json
import re
import time
import cv2

# API密钥
API_KEY = "W9YO4qky0hTC4AK2RNz2WJBX"
SECRET_KEY = "gaigwFRh8J6veuL6KDl0hMvMVxF6eeH9"

# 初始化 CvBridge
bridge = CvBridge()


# 将ROS图像消息转换并保存为图像文件
def capture_image_and_save(msg, image_path='/home/ws/src/robot_slam/image/captured_image.jpg'):
    try:
        # 将ROS图像消息转换为OpenCV格式
        cv_image = bridge.imgmsg_to_cv2(msg, "bgr8")

        # 保存图像
        cv2.imwrite(image_path, cv_image)
        print("图像已保存到 {image_path}")
        return True
    except CvBridgeError as e:
        print("转换图像消息时出错: {e}")
        return False


# 获取百度API的Access Token
def get_access_token():
    url = "https://aip.baidubce.com/oauth/2.0/token"
    params = {
        "grant_type": "client_credentials",
        "client_id": API_KEY,
        "client_secret": SECRET_KEY
    }
    response = requests.post(url, params=params)
    data = response.json()
    return data.get("access_token")


# 将图像文件编码为Base64
def get_file_content_as_base64(file_path):
    with open(file_path, "rb") as file:
        return base64.b64encode(file.read()).decode()


# 发送图像数据给百度AI进行处理
def AI(image_base64):
    access_token = get_access_token()
    if not access_token:
        rospy.logerr("无法获取Access Token，程序退出。")
        return None

    url = "https://aip.baidubce.com/rest/2.0/image-classify/v1/image-understanding/request?access_token=" + access_token
    url1 = "https://aip.baidubce.com/rest/2.0/image-classify/v1/image-understanding/get-result?access_token=" + access_token

    payload = json.dumps({
        "image": image_base64,
        "question": "直接输出一个数表示计算结果"
    })
    headers = {'Content-Type': 'application/json'}

    response = requests.post(url, headers=headers, data=payload)
    if response.status_code != 200:
        print("请求失败：{response.status_code}")
        return None

    regex = r'"task_id":"([^"]+)"'
    match = re.search(regex, response.text)
    if not match:
        print("无法从响应中获取任务ID: {response.text}")
        return None

    taskid = match.group(1)
    time.sleep(6)  # 等待任务完成

    payload = json.dumps({"task_id": taskid})
    response = requests.post(url1, headers=headers, data=payload)
    result = response.json()

    description = result.get('result', {}).get('description', '')

    if description:
        print("AI 识别结果: {description}")
        return int(description)
    else:
        rospy.logwarn("未能获取识别结果")
        return None


def image_callback(msg):
    image_path = '/home/ws/src/robot_slam/image/captured_image.jpg'
    global allow_capture, ai_result  # 声明全局变量
    if allow_capture:
        # 保存图像到指定路径
        if capture_image_and_save(msg, image_path):
            # 将图像编码为Base64
            image_base64 = get_file_content_as_base64(image_path)
            # 调用AI接口处理图像，并获取返回结果
            ai_result = AI(image_base64)

            # 输出AI返回的结果
            if ai_result is not None:
                print("AI识别结果: {ai_result}")
                # 可以在这里将 ai_result 发布到其他话题
            else:
                rospy.logwarn("AI未返回有效结果")

            # 设置标志位为False，确保只保存一次，直到重置
            allow_capture = False



# if __name__ == '__main__':
#     AI()



