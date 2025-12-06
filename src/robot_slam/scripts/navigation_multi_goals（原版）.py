#!/usr/bin/env python2
# -*- coding:utf-8 -*-
import time
from AI_MX import AI,image_callback
import rospy
from std_msgs.msg import Int32

import actionlib
from actionlib_msgs.msg import *
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseWithCovarianceStamped
from tf_conversions import transformations
from math import pi
from std_msgs.msg import String
from geometry_msgs.msg import Point

from ar_track_alvar_msgs.msg import AlvarMarkers
from ar_track_alvar_msgs.msg import AlvarMarker
import os
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from capture_and_upload import image_callback
from cv_bridge import CvBridge
from shangchuan import riddle_to_number
from sensor_msgs.msg import Image
from imagenb import imagenb

from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import requests


id = 0
find_id = 0
find_id_1 = 0
find_id_2 = 0
image_saved = False
ai_result = None
allow_capture = True
bridge = CvBridge()
flog = False
NAV_END = None
operator = None

# 创建CvBridge对象
bridge = CvBridge()

# 标志位，标记是否已经保存了图片
image_saved = False

music1_path = "~/voice/'1.mp3'"
music2_path = "~/voice/'2.mp3'"
music3_path = "~/voice/'3.mp3'"
music4_path = "~/voice/'4.mp3'"
music5_path = "~/voice/'5.mp3'"
music6_path = "~/voice/'6.mp3'"
music7_path = "~/voice/'7.mp3'"
music8_path = "~/voice/'8.mp3'"
musict1_path = "~/voice/'task1.mp3'"
musict2_path = "~/voice/'task2.mp3'"
musict3_path = "~/voice/'task3.mp3'"
musict4_path = "~/voice/'task4.mp3'"
musict5_path = "~/voice/'task5.mp3'"
musict6_path = "~/voice/'task6.mp3'"
musict7_path = "~/voice/'task7.mp3'"
musict8_path = "~/voice/'task8.mp3'"
musictend_path = "~/voice/'end.mp3'"


class navigation_demo:
    def __init__(self):
        self.set_pose_pub = rospy.Publisher('/initialpose', PoseWithCovarianceStamped, queue_size=5)
        self.move_base = actionlib.SimpleActionClient("move_base", MoveBaseAction)
        self.move_base.wait_for_server(rospy.Duration(60))
        self.nav_end_pub = rospy.Subscriber('nav_end_topic',Int32,self.nav_end_callback)
        self.operator_sub = rospy.Subscriber('operator_topic',String,self.operator_callback)
        self.ar_sub=rospy.Subscriber('/ar_pose_marker',AlvarMarkers,self.ar_cb)
        self.find_sub=rospy.Subscriber('/object_position',Point,self.find_cb)
        self.arrive_pub=rospy.Publisher('/voiceWords',String,queue_size=10)
        self.lidar_sub = rospy.Subscriber('/scan', LaserScan, self.lidar_callback)
        self.cmd_pub = rospy.Publisher('cmd_vel', Twist, queue_size=10)
        self.publisher = rospy.Publisher("audio_topic",String,queue_size=10)
        self.operators = {
             '+':self.add,
             '-':self.subtract,
             '*':self.multiply,
             '/':self.divide
             }


    def nav_end_callback(self,msg):
        global NAV_END
        NAV_END = msg.data
        print("%s"% NAV_END)

    def operator_callback(self,msg):
        global find_id,find_id_1,find_id_2,operator
        operator = msg.data
        print("%s"% operator)

    def add(self,a,b):
        return a + b
    
    def subtract(self,a,b):
        return a - b
 
    def multiply(self,a,b):
        return a * b

    def divide(self,a,b):
        if b == 0:
           raise ValueError("除数不能为0")
        return a / b

    def ar_cb(self,data):
            global id
            for marker in data.markers:
                id=marker.id
        
    def find_cb(self,data):
            global find_id
            point_msg=data
            if(point_msg.z>=1 and point_msg.z<=10):
                find_id=1
            if(point_msg.z>=11 and point_msg.z<=20):
                find_id=2
            if(point_msg.z>=21 and point_msg.z<=30):
                find_id=3
            if(point_msg.z>=31 and point_msg.z<=40):
                find_id=4
            if(point_msg.z>=81 and point_msg.z<=91):
                find_id=5
            if(point_msg.z>=41 and point_msg.z<=50):
                find_id=5
            if(point_msg.z>=51 and point_msg.z<=60):
                find_id=6
            if(point_msg.z>=61 and point_msg.z<=70):
                find_id=7
            if(point_msg.z>=71 and point_msg.z<=80):
                find_id=8

    def set_pose(self, p):
        if self.move_base is None:
            return False
        
        x, y, th = p

        pose = PoseWithCovarianceStamped()
        pose.header.stamp = rospy.Time.now()
        pose.header.frame_id = 'map'
        pose.pose.pose.position.x = x
        pose.pose.pose.position.y = y
        q = transformations.quaternion_from_euler(0.0, 0.0, th/180.0*pi)
        pose.pose.pose.orientation.x = q[0]
        pose.pose.pose.orientation.y = q[1]
        pose.pose.pose.orientation.z = q[2]
        pose.pose.pose.orientation.w = q[3]

        self.set_pose_pub.publish(pose)
        return True
    
    def _done_cb(self, status, result):
        rospy.loginfo("navigation done! status:%d result:%s"%(status, result))
        arrive_str = "arrived to traget point"
        self.arrive_pub.publish(arrive_str)

    def _active_cb(self):
        rospy.loginfo("[Navi] navigation has be actived")

    def _feedback_cb(self, feedback):
        msg = feedback
        #rospy.loginfo("[Navi] navigation feedback\r\n%s"%feedback)
    
    def goto(self, p):
        rospy.loginfo("[Navi] goto %s"%p)
        #arrive_str = "going to next point"
        #self.arrive_pub.publish(arrive_str)
        goal = MoveBaseGoal()

        goal.target_pose.header.frame_id = 'map'
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x = p[0]
        goal.target_pose.pose.position.y = p[1]
        q = transformations.quaternion_from_euler(0.0, 0.0, p[2]/180.0*pi)
        goal.target_pose.pose.orientation.x = q[0]
        goal.target_pose.pose.orientation.y = q[1]
        goal.target_pose.pose.orientation.z = q[2]
        goal.target_pose.pose.orientation.w = q[3]

        self.move_base.send_goal(goal, self._done_cb, self._active_cb, self._feedback_cb)
        result = self.move_base.wait_for_result(rospy.Duration(60))
        if not result:
            self.move_base.cancel_goal()
            rospy.loginfo("Timed out achieving goal")
        else:
            state = self.move_base.get_state()
            if state == GoalStatus.SUCCEEDED:
                rospy.loginfo("reach goal %s succeeded!"%p)
        return True

    def publish_audio(self):
      publish_count = 2
      while not rospy.is_shutdown() and publish_count > 0:
          audio_data = ""
          self.publisher.publish(audio_data)
          rospy.loginfo("Published: %s", audio_data)
          publish_count -= 1
          rate = rospy.Rate(1) 
          rate.sleep()
 
   
    def cancel(self):
        self.move_base.cancel_all_goals()
        return True
    
    def lidar_callback(self,msg):
        global fMidDist, fMidDist1, fMidDist2, fMidDist3
        fMidDist = msg.ranges[0] 
        fMidDist1 = msg.ranges[180]
        fMidDist2 = msg.ranges[360]
        fMidDist3 = msg.ranges[515]

if __name__ == "__main__":
    nextarea=1
    rospy.init_node('navigation_demo',anonymous=True)
    
    goalListX = rospy.get_param('~goalListX', '2.0, 2.0')
    goalListY = rospy.get_param('~goalListY', '2.0, 4.0')
    goalListYaw = rospy.get_param('~goalListYaw', '0, 90.0')

    goals = [[float(x), float(y), float(yaw)] for (x, y, yaw) in zip(goalListX.split(","),goalListY.split(","),goalListYaw.split(","))]
    print ('Please input to continue: ')
    input = raw_input()
    print (goals)
    r = rospy.Rate(1)
    r.sleep()
    navi = navigation_demo()
    if (input == '5' or input == '4' or input == '3' or input == '2' or input == '1'):
        try:
          navi.publish_audio()
        except rospy.ROSInterruptException:
          pass

        while not rospy.is_shutdown():
             if NAV_END is not None and operator is not None:
                break 
             else:
                rospy.sleep(1)

    rospy.set_param('image_saved', False)
		# 订阅图像主题，确保与你的小车摄像头主题一致
    image_topic = "/usb_cam/image_raw"
    rospy.Subscriber(image_topic, Image, image_callback)
		# 等待图片保存
		 # 等待图像消息被回调处理
    rospy.wait_for_message(image_topic, Image)  # 等待图像消息

    rospy.sleep(2)
		# 保持节点运行
    flog = False
    url = upload_image_to_oss()

    if url:
                print('图片的公开URL: {}'.format(url))
    			# 调用 chat_with_image 函数并输出结果
                try:
                    find_id_1 = int(chat_with_image(url))
                    id = find_id_1
                    print(find_id_1)
                except Exception as e:
                    print("上传失败", str(e))
            		#find_id = 2
    else:
                print("上传失败")
                
		#try:
		#	url = upload_image_to_oss()
		#	print('图片的公开URL: {}'.format(url))

		# 暂停5秒
		

		# 发送图像到 OpenAI 并获取响应
		
		#	find_id = int(chat_with_image(url))
		#	print(find_id)
		#except Exception as e:
		#	print("上传失败",str(e))
		#	find_id = 2
