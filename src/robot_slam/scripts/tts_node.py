#!/usr/bin/env python2
# -*- coding: utf-8 -*-

import rospy
import subprocess
from std_msgs.msg import String


class TTSNode:
    def __init__(self):
        """TTS节点初始化"""
        rospy.init_node('tts_node')
        rospy.Subscriber('/speech/output', String, self.speak_callback)
        rospy.loginfo("TTS节点启动成功")

    def speak_callback(self, msg):
        """语音播报回调函数
        Args:
            msg (String): 包含待播报文本的ROS消息
        """
        text = msg.data
        rospy.loginfo("播报文本: {}".format(text))

        try:
            # 使用优化参数的espeak合成语音：语速100，音调40
            cmd = (
                "espeak -vzh -s100 -p70 \"{}\" "
                "--stdout | aplay -q"
            ).format(text)
            subprocess.Popen(cmd, shell=True)
        except Exception as e:
            rospy.logerr("语音播报错误: {}".format(e))


if __name__ == '__main__':
    try:
        node = TTSNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
