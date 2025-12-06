#!/usr/bin/env python2
# -*- coding: utf-8 -*-

import rospy
import threading
from std_msgs.msg import String
from xfyun_asr import XfyunASR  # 引用你的讯飞类

class SpeechRecognitionNode:
    def __init__(self):
        rospy.init_node('speech_recognition_node')
        
        # 初始化讯飞API（填入你的凭证）
        self.asr = XfyunASR(
            app_id="bab7bff7", 
            api_key="7821216a2e260271e47415b2074aa1b3", 
            api_secret="OWM5NTkyODZjMjk1ZTA5YjgyZmY5ZmZm"
        )
 
        # 发布识别结果和任务命令
        self.result_pub = rospy.Publisher('/speech/result', String, queue_size=10)
        self.task_pub = rospy.Publisher('/task_command', String, queue_size=10)
        
        # 启动识别线程
        self.running = True
        self.recognition_thread = threading.Thread(target=self.recognition_loop)
        self.recognition_thread.daemon = True
        self.recognition_thread.start()
        
        rospy.loginfo("语音识别节点启动成功")
    
    def recognition_loop(self):
        """持续执行语音识别的循环"""
        while self.running and not rospy.is_shutdown():
            try:
                terminal, operation = self.asr.recognize()
                
                # 检查是否识别到有效命令
                if terminal or operation:
		    result_text = "终点:{}, 操作:{}".format(terminal, operation)
                    self.result_pub.publish(result_text)
                    
                    # 根据识别结果生成任务命令
                    if terminal:
                        self.task_pub.publish("terminal_{terminal}")
                    if operation:
                        self.task_pub.publish("operation_{operation}")
                    
                    rospy.loginfo("识别到命令: {result_text}")
            except Exception as e:
                rospy.logerr("语音识别错误: {str(e)}")
