# -*- coding:utf-8 -*-
from sensor_msgs.msg import Image
import rospy
#from shangchuan import chat_with_image,upload_image_to_oss
from capture_and_upload import image_callback

def imagenb():
    image_topic = "/usb_cam/image_raw"
    rospy.Subscriber(image_topic, Image, image_callback)
    # 保持节点运行
    # rospy.spin()
    flog = False
    url = upload_image_to_oss()
    print('图片的公开URL: {}'.format(url))

    # 暂停5秒
    rospy.sleep(5)
    prompt = ""
    # 发送图像到 OpenAI 并获取响应
    a = chat_with_image(url)
    if 1 <= a <= 8:
        return a
    else:
        print("大模型未识别，改用ros")
        return None  # 可以选择返回 None，表示无有效结果

