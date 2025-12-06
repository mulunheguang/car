#!/usr/bin/env python2
# -*- coding: utf-8 -*-

import rospy
import os
import sys
import time
import subprocess
import re
import threading
from std_msgs.msg import String

sys.path.append(os.path.expanduser('~/ws/src/robot_slam/scripts/'))
from xfyun_asr import XfyunASR


class ShootSpeechNode:
    def __init__(self):
        """初始化语音识别节点"""
        rospy.init_node('shoot_speech_node', anonymous=True)

        # 创建结果发布者
        self.result_pub = rospy.Publisher('/speech/result', String, queue_size=10)
        self.task_pub = rospy.Publisher('/task_command', String, queue_size=10)
        self.speech_pub = rospy.Publisher('/speech/output', String, queue_size=10)

        # 添加状态发布者，用于通知其他节点当前状态
        self.status_pub = rospy.Publisher('/speech/status', String, queue_size=10)

        # 倒计时控制变量
        self.countdown_active = False
        self.record_duration = 6  # 默认录音时间

        # 初始化讯飞语音识别
        self.asr = XfyunASR(
            app_id="c9c89354",
            api_key="07f5ee37928fd1ceebb76c02730863fa",
            api_secret="MjM5MzBlNTliNDBkNmJlZTA4NWIyM2I1"
        )

        # 中文数字映射
        self.chinese_numbers = {
            "一": 1, "二": 2, "三": 3, "四": 4, "五": 5,
            "六": 6, "七": 7, "八": 8
        }

        # 倒计时线程函数
        def countdown_thread(duration):
            self.countdown_active = True
            for i in range(duration, 0, -1):
                if not self.countdown_active:
                    break
                msg = "录音中，最多还剩 {} 秒...".format(i)
                rospy.loginfo(msg)
                self.speech_pub.publish(msg)
                time.sleep(1)
            self.countdown_active = False

        # 录音函数
        def record_audio(duration=4):  # 改为4秒
            self.record_duration = duration
            temp_file = "/tmp/xfyun_command.wav"

            rospy.set_param('/shooting/recording', True)
            self.status_pub.publish("recording")

            rospy.loginfo("开始录音，请说话...")
            self.speech_pub.publish("开始录音，请说话...")

            # 使用VAD的rec命令
            cmd = "rec -q -r 16000 -c 1 -b 16 -e signed-integer {} silence 1 0.1 1% 1 1.4 1% trim 0 {} 2>/dev/null".format(
                temp_file, duration)
            subprocess.call(cmd, shell=True)

            rospy.delete_param('/shooting/recording')
            self.status_pub.publish("processing")

            rospy.loginfo("录音完成，正在处理...")
            self.speech_pub.publish("录音完成，正在识别...")
            return temp_file

        self.asr.record_audio = record_audio
        self.asr.parse_command = lambda text: text

        # rospy.loginfo("射击任务语音识别节点启动成功，自动开始识别...")
        rospy.loginfo("射击任务语音识别节点启动成功，等待开始信号...")
        self.start_sub = rospy.Subscriber('/shoot_start', String, self.handle_start)

        # 自动开始识别，不需要等待输入
        # self.start_recognition()

    def handle_start(self, msg):
        if msg.data == "start":
            rospy.loginfo("收到开始信号，启动语音识别")
            self.speech_pub.publish("收到开始信号，准备开始语音识别")
            self.status_pub.publish("started")  # 发布状态消息
            self.start_recognition()

    def start_recognition(self):
        """执行语音识别"""
        prompt_msg = "请说出旋转值(1-5)和移动值(6-8)，例如：旋转3移动6，或1号6号"
        self.speech_pub.publish(prompt_msg)
        rospy.loginfo(prompt_msg)

        for attempt in range(3):  # 最多尝试3次
            try:
                # 调用语音识别API（此过程中会录音）
                # This "等待语音识别结果" message should be deleted from here
                # It was moved to the record_audio function

                result = self.asr.recognize()
                # 检查返回值类型
                if isinstance(result, tuple):
                    result = result[0]

                if not result:
                    self.speech_pub.publish("未识别到语音，请重新说出旋转值和移动值")
                    rospy.logwarn("语音识别返回空结果，尝试重新识别...")
                    continue

                # 确保结果是字符串
                result = result.decode('utf-8') if isinstance(result, str) else result
                rospy.loginfo("语音识别原始结果: %s", result)

                # 如果只识别到一个数字，尝试解析它而不是重新识别
                # 因为可能用户会分开说"1号"和"6号"
                if len(result) <= 5:  # 如果结果短（如只有"1号"），尝试解析
                    rospy.loginfo("识别结果较短: %s，尝试解析...", result)

                # 使用正则表达式提取数字（识别阿拉伯数字，包括在"号"之前的数字）
                numbers = re.findall(r'(\d+)', result)
                rospy.loginfo("提取到的数字: %s", numbers)

                # 解析结果中的数字（包括中文数字）
                rotate_val = None
                move_val = None

                # 处理从正则表达式提取的数字
                for num_str in numbers:
                    num = int(num_str)
                    if 1 <= num <= 5 and rotate_val is None:
                        rotate_val = num
                    elif 6 <= num <= 8 and move_val is None:
                        move_val = num

                # 处理中文数字
                for ch_num, num in self.chinese_numbers.items():
                    if ch_num in result:
                        if 1 <= num <= 5 and rotate_val is None:
                            rotate_val = num
                        elif 6 <= num <= 8 and move_val is None:
                            move_val = num

                rospy.loginfo("解析结果 - 旋转值: %s, 移动值: %s",
                              rotate_val if rotate_val is not None else "未识别",
                              move_val if move_val is not None else "未识别")

                if rotate_val is not None and move_val is not None:
                    result_msg = "旋转值:{}, 移动值:{}".format(rotate_val, move_val)
                    task_msg = "rotate_{}_move_{}".format(rotate_val, move_val)

                    # 发布识别结果
                    self.result_pub.publish(result_msg)
                    self.task_pub.publish(task_msg)
                    self.speech_pub.publish("识别成功: {}".format(result_msg))
                    self.status_pub.publish("completed")  # 发布完成状态

                    # 存储到ROS参数服务器
                    rospy.set_param('/shooting/rotate_value', rotate_val)
                    rospy.set_param('/shooting/move_value', move_val)

                    rospy.loginfo("成功识别并发布结果: %s", result_msg)
                    return
                elif rotate_val is not None and move_val is None:
                    # 如果只识别到旋转值，提示用户再说一次移动值
                    prompt_msg = "已识别到旋转值{}，请说出移动值(6-8)".format(rotate_val)
                    self.speech_pub.publish(prompt_msg)
                    rospy.loginfo(prompt_msg)
                    # 再次录音识别移动值
                    try:
                        result2 = self.asr.recognize()
                        if isinstance(result2, tuple):
                            result2 = result2[0]
                        result2 = result2.decode('utf-8') if isinstance(result2, str) else result2
                        rospy.loginfo("第二次识别结果: %s", result2)

                        # 从第二次识别中提取移动值
                        numbers2 = re.findall(r'(\d+)', result2)
                        for num_str in numbers2:
                            num = int(num_str)
                            if 6 <= num <= 8:
                                move_val = num
                                break

                        # 也检查中文数字
                        for ch_num, num in self.chinese_numbers.items():
                            if ch_num in result2 and 6 <= num <= 8:
                                move_val = num
                                break

                        if move_val is not None:
                            result_msg = "旋转值:{}, 移动值:{}".format(rotate_val, move_val)
                            task_msg = "rotate_{}_move_{}".format(rotate_val, move_val)
                            self.result_pub.publish(result_msg)
                            self.task_pub.publish(task_msg)
                            self.speech_pub.publish("识别成功，{}".format(result_msg))
                            rospy.set_param('/shooting/rotate_value', rotate_val)
                            rospy.set_param('/shooting/move_value', move_val)
                            rospy.loginfo("成功识别并发布结果: %s", result_msg)
                            return
                    except Exception as e:
                        rospy.logerr("第二次识别出错: %s", e)

                self.speech_pub.publish("未能识别到有效的数字，请说出旋转值(1-5)和移动值(6-8)")
                rospy.logwarn("未能识别到有效的旋转值和移动值，重试...")

            except Exception as e:
                rospy.logerr("语音识别出错: %s", e)
                self.speech_pub.publish("请重新说出旋转值(1-5)和移动值(6-8)")

        # 语音识别失败，提供手动输入
        self.speech_pub.publish("多次识别失败，请手动输入")
        self.manual_input()

    def manual_input(self):
        """手动输入备选方案"""
        rospy.set_param('/shooting/manual_input', True)
        try:
            rospy.loginfo("请手动输入旋转值(1-5):")
            rotate_val = int(raw_input())
            rospy.loginfo("请手动输入移动值(6-8):")
            move_val = int(raw_input())

            # 验证输入值
            if 1 <= rotate_val <= 5 and 6 <= move_val <= 8:
                result_msg = "旋转值:{}, 移动值:{}".format(rotate_val, move_val)
                task_msg = "rotate_{}_move_{}".format(rotate_val, move_val)

                # 发布结果
                self.result_pub.publish(result_msg)
                self.task_pub.publish(task_msg)
                self.speech_pub.publish("手动输入成功，{}".format(result_msg))

                # 存储到ROS参数服务器
                rospy.set_param('/shooting/rotate_value', rotate_val)
                rospy.set_param('/shooting/move_value', move_val)

                rospy.loginfo("手动输入成功: %s", result_msg)
            else:
                rospy.logwarn("输入值超出有效范围，使用默认值")
                self.use_default_values()
        except:
            rospy.logwarn("手动输入错误，使用默认值")
            self.use_default_values()

    def use_default_values(self):
        """使用默认值"""
        rotate_val = 3
        move_val = 7

        result_msg = "旋转值:{}, 移动值:{}".format(rotate_val, move_val)
        task_msg = "rotate_{}_move_{}".format(rotate_val, move_val)

        # 发布默认结果
        self.result_pub.publish(result_msg)
        self.task_pub.publish(task_msg)
        self.speech_pub.publish("使用默认值，{}".format(result_msg))

        # 存储到ROS参数服务器
        rospy.set_param('/shooting/rotate_value', rotate_val)
        rospy.set_param('/shooting/move_value', move_val)

        rospy.loginfo("使用默认值: %s", result_msg)


if __name__ == '__main__':
    try:
        node = ShootSpeechNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
