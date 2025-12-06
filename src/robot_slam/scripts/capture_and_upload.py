# -*- coding:utf-8 -*-

import rospy
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import requests

# 创建CvBridge对象
bridge = CvBridge()

# 标志位，标记是否已经保存了图片
image_saved = False


# 图像回调函数，接收并保存图像
def image_callback(msg):
      # 获取全局的 image_saved 状态
    image_saved = rospy.get_param('image_saved', False)  # 默认值为 False

    #print("Current image_saved value: {image_saved}")  # 调试用，检查值
    if not image_saved:  # 只有当图片未保存时才执行
        try:
            # 将ROS图像消息转换为OpenCV格式
            cv_image = bridge.imgmsg_to_cv2(msg, "bgr8")

            # 指定保存目录和文件名
            image_path = '/home/ws/src/robot_slam/image/captured_image.jpg'

            # 保存图像到指定目录
            cv2.imwrite(image_path, cv_image)
            print("Image saved at {image_path}")


             # 设置图像保存标志
            rospy.set_param('image_saved', True)
        except Exception as e:
            rospy.logerr("Error saving or uploading image: %s", str(e))




