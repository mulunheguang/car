#!/usr/bin/env python
# -*- coding:utf-8 -*-
import time
from AI_MX import AI,image_callback
import rospy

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
from shangchuan import chat_with_image,upload_image_to_oss
from sensor_msgs.msg import Image
from imagenb import imagenb

from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import requests


id = 0
find_id = 0
image_saved = False
ai_result = None
allow_capture = True
bridge = CvBridge()
flog = False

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
	self.ar_sub=rospy.Subscriber('/ar_pose_marker',AlvarMarkers,self.ar_cb)
	self.find_sub=rospy.Subscriber('/object_position',Point,self.find_cb)
	self.arrive_pub=rospy.Publisher('/voiceWords',String,queue_size=10)
        self.lidar_sub = rospy.Subscriber('/scan', LaserScan, self.lidar_callback)
        self.cmd_pub = rospy.Publisher('cmd_vel', Twist, queue_size=10)
  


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

    def cancel(self):
        self.move_base.cancel_all_goals()
        return True
	
    def lidar_callback(self,msg):
        global fMidDist, fMidDist1, fMidDist2, fMidDist3
    	fMidDist = msg.ranges[0] 
    	fMidDist1 = msg.ranges[180]
    	fMidDist2 = msg.ranges[360]
    	fMidDist3 = msg.ranges[515]




    def right1(self):

    	twist = Twist()
    	twist.linear.x = 0
    	twist.linear.y = -0.2
    	twist.angular.z = 0

    	distance_threshold4 = 0.568 

    	rate = rospy.Rate(10)  
    	while not rospy.is_shutdown():
	    if fMidDist1 < distance_threshold4:
	    	twist.linear.x = 0.0
		twist.linear.y = 0
	    	twist.angular.z = 0.0
	    	self.cmd_pub.publish(twist)

	    	break
	    else:
	        self.cmd_pub.publish(twist)
	    rate.sleep()



    def backward1(self):

    	twist = Twist()
    	twist.linear.x = -0.2
    	twist.linear.y = 0
    	twist.angular.z = 0

    	distance_threshold2 = 0.62  

    	rate = rospy.Rate(10)
        while not rospy.is_shutdown():
	    if fMidDist < distance_threshold2:
	    	twist.linear.x = 0.0
		twist.linear.y = 0
	    	twist.angular.z = 0.0
	    	self.cmd_pub.publish(twist)

	    	break
	    else:
	    	self.cmd_pub.publish(twist)
	    rate.sleep()


    def left1(self):

    	twist = Twist()
    	twist.linear.x = 0
    	twist.linear.y = 0.2
    	twist.angular.z = 0

    	distance_threshold3 = 0.635  

    	rate = rospy.Rate(10)
    	while not rospy.is_shutdown():
	    if fMidDist3 < distance_threshold3:
	    	twist.linear.x = 0.0
		twist.linear.y = 0
	    	twist.angular.z = 0.0
	    	self.cmd_pub.publish(twist)
	    
	    	break
	    else:
	    	self.cmd_pub.publish(twist)
	    rate.sleep()


    def straight1(self):

    	twist = Twist()
    	twist.linear.x = 0.2
    	twist.linear.y = 0
    	twist.angular.z = 0

    	distance_threshold1 = 0.53  

    	rate = rospy.Rate(10)
    	while not rospy.is_shutdown():
	    if fMidDist2 < distance_threshold1:
	    	twist.linear.x = 0.0
		twist.linear.y = 0
	    	twist.angular.z = 0.0
	    	self.cmd_pub.publish(twist)
	    
	    	break
	    else:
	    	self.cmd_pub.publish(twist)
	    rate.sleep()
    def right2(self):

    	twist = Twist()
    	twist.linear.x = 0
    	twist.linear.y = -0.2
    	twist.angular.z = 0

    	distance_threshold4 = 0.56 

    	rate = rospy.Rate(10)  
    	while not rospy.is_shutdown():
	    if fMidDist1 < distance_threshold4:
	    	twist.linear.x = 0.0
		twist.linear.y = 0
	    	twist.angular.z = 0.0
	    	self.cmd_pub.publish(twist)

	    	break
	    else:
	        self.cmd_pub.publish(twist)
	    rate.sleep()



    def backward2(self):

    	twist = Twist()
    	twist.linear.x = -0.2
    	twist.linear.y = 0
    	twist.angular.z = 0

    	distance_threshold2 = 0.665  

    	rate = rospy.Rate(10)
        while not rospy.is_shutdown():
	    if fMidDist < distance_threshold2:
	    	twist.linear.x = 0.0
		twist.linear.y = 0
	    	twist.angular.z = 0.0
	    	self.cmd_pub.publish(twist)

	    	break
	    else:
	    	self.cmd_pub.publish(twist)
	    rate.sleep()


    def left2(self):

    	twist = Twist()
    	twist.linear.x = 0
    	twist.linear.y = 0.2
    	twist.angular.z = 0

    	distance_threshold3 = 0.580  

    	rate = rospy.Rate(10)
    	while not rospy.is_shutdown():
	    if fMidDist3 < distance_threshold3:
	    	twist.linear.x = 0.0
		twist.linear.y = 0
	    	twist.angular.z = 0.0
	    	self.cmd_pub.publish(twist)
	    
	    	break
	    else:
	    	self.cmd_pub.publish(twist)
	    rate.sleep()


    def straight2(self):

    	twist = Twist()
    	twist.linear.x = 0.2
    	twist.linear.y = 0
    	twist.angular.z = 0

    	distance_threshold1 = 0.54  

    	rate = rospy.Rate(10)
    	while not rospy.is_shutdown():
	    if fMidDist2 < distance_threshold1:
	    	twist.linear.x = 0.0
		twist.linear.y = 0
	    	twist.angular.z = 0.0
	    	self.cmd_pub.publish(twist)
	    
	    	break
	    else:
	    	self.cmd_pub.publish(twist)
	    rate.sleep()
    def right3(self):

    	twist = Twist()
    	twist.linear.x = 0
    	twist.linear.y = -0.2
    	twist.angular.z = 0

    	distance_threshold4 = 0.555 

    	rate = rospy.Rate(10)  
    	while not rospy.is_shutdown():
	    if fMidDist1 < distance_threshold4:
	    	twist.linear.x = 0.0
		twist.linear.y = 0
	    	twist.angular.z = 0.0
	    	self.cmd_pub.publish(twist)

	    	break
	    else:
	        self.cmd_pub.publish(twist)
	    rate.sleep()



    def backward3(self):

    	twist = Twist()
    	twist.linear.x = -0.2
    	twist.linear.y = 0
    	twist.angular.z = 0

    	distance_threshold2 = 0.655  

    	rate = rospy.Rate(10)
        while not rospy.is_shutdown():
	    if fMidDist < distance_threshold2:
	    	twist.linear.x = 0.0
		twist.linear.y = 0
	    	twist.angular.z = 0.0
	    	self.cmd_pub.publish(twist)

	    	break
	    else:
	    	self.cmd_pub.publish(twist)
	    rate.sleep()


    def left3(self):

    	twist = Twist()
    	twist.linear.x = 0
    	twist.linear.y = 0.2
    	twist.angular.z = 0

    	distance_threshold3 = 0.61  

    	rate = rospy.Rate(10)
    	while not rospy.is_shutdown():
	    if fMidDist3 < distance_threshold3:
	    	twist.linear.x = 0.0
		twist.linear.y = 0
	    	twist.angular.z = 0.0
	    	self.cmd_pub.publish(twist)
	    
	    	break
	    else:
	    	self.cmd_pub.publish(twist)
	    rate.sleep()


    def straight3(self):

    	twist = Twist()
    	twist.linear.x = 0.2
    	twist.linear.y = 0
    	twist.angular.z = 0

    	distance_threshold1 = 0.57  

    	rate = rospy.Rate(10)
    	while not rospy.is_shutdown():
	    if fMidDist2 < distance_threshold1:
	    	twist.linear.x = 0.0
		twist.linear.y = 0
	    	twist.angular.z = 0.0
	    	self.cmd_pub.publish(twist)
	    
	    	break
	    else:
	    	self.cmd_pub.publish(twist)
	    rate.sleep()

    def right4(self):

    	twist = Twist()
    	twist.linear.x = 0
    	twist.linear.y = -0.2
    	twist.angular.z = 0

    	distance_threshold4 = 0.555 

    	rate = rospy.Rate(10)  
    	while not rospy.is_shutdown():
	    if fMidDist1 < distance_threshold4:
	    	twist.linear.x = 0.0
		twist.linear.y = 0
	    	twist.angular.z = 0.0
	    	self.cmd_pub.publish(twist)

	    	break
	    else:
	        self.cmd_pub.publish(twist)
	    rate.sleep()



    def backward4(self):

    	twist = Twist()
    	twist.linear.x = -0.2
    	twist.linear.y = 0
    	twist.angular.z = 0

    	distance_threshold2 = 0.63  

    	rate = rospy.Rate(10)
        while not rospy.is_shutdown():
	    if fMidDist < distance_threshold2:
	    	twist.linear.x = 0.0
		twist.linear.y = 0
	    	twist.angular.z = 0.0
	    	self.cmd_pub.publish(twist)

	    	break
	    else:
	    	self.cmd_pub.publish(twist)
	    rate.sleep()


    def left4(self):

    	twist = Twist()
    	twist.linear.x = 0
    	twist.linear.y = 0.2
    	twist.angular.z = 0

    	distance_threshold3 = 0.60  

    	rate = rospy.Rate(10)
    	while not rospy.is_shutdown():
	    if fMidDist3 < distance_threshold3:
	    	twist.linear.x = 0.0
		twist.linear.y = 0
	    	twist.angular.z = 0.0
	    	self.cmd_pub.publish(twist)
	    
	    	break
	    else:
	    	self.cmd_pub.publish(twist)
	    rate.sleep()


    def straight4(self):

    	twist = Twist()
    	twist.linear.x = 0.2
    	twist.linear.y = 0
    	twist.angular.z = 0

    	distance_threshold1 = 0.565  

    	rate = rospy.Rate(10)
    	while not rospy.is_shutdown():
	    if fMidDist2 < distance_threshold1:
	    	twist.linear.x = 0.0
		twist.linear.y = 0
	    	twist.angular.z = 0.0
	    	self.cmd_pub.publish(twist)
	    
	    	break
	    else:
	    	self.cmd_pub.publish(twist)
	    rate.sleep()

    def backwardlast(self):

    	twist = Twist()
    	twist.linear.x = -0.2
    	twist.linear.y = 0
    	twist.angular.z = 0

    	distance_threshold2 = 0.36  

    	rate = rospy.Rate(10)
        while not rospy.is_shutdown():
	    if fMidDist < distance_threshold2:
	    	twist.linear.x = 0.0
		twist.linear.y = 0
	    	twist.angular.z = 0.0
	    	self.cmd_pub.publish(twist)

	    	break
	    else:
	    	self.cmd_pub.publish(twist)
	    rate.sleep()

    def rightlast(self):

    	twist = Twist()
    	twist.linear.x = 0
    	twist.linear.y = -0.2
    	twist.angular.z = 0

    	distance_threshold4 = 0.295 

    	rate = rospy.Rate(10)  
    	while not rospy.is_shutdown():
	    if fMidDist1 < distance_threshold4:
	    	twist.linear.x = 0.0
		twist.linear.y = 0
	    	twist.angular.z = 0.0
	    	self.cmd_pub.publish(twist)

	    	break
	    else:
	        self.cmd_pub.publish(twist)
	    rate.sleep()
	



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
	print('goto [0]:',goals[0])
        navi.goto(goals[0])
	rospy.sleep(2)
	print(find_id)
	if (input == '1'):#1
		'''print('123456')
		image_topic = "/usb_cam/image_raw"
		rospy.Subscriber(image_topic,Image,image_callback)
		find_id = ai_result'''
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
                        find_id = int(chat_with_image(url))
            		print(find_id)
                    except Exception as e:
            		print("上传失败", str(e))
            		find_id = 2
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
	if (find_id == 0):
		rospy.sleep(4)
		print(find_id)
	
	if (find_id == 1 or id == 1):
		os.system('mplayer %s' % musict1_path)
		print('goto [1]:',goals[1])
		navi.goto(goals[1])
		navi.backward1()
		navi.right1()
		os.system('mplayer %s' % music1_path)
        	rospy.sleep(1)
		navi.goto([1.23,-1.32,0])#1.04 0.25
		print('goto [mid]:',[1.65,-1.60,167])
		navi.goto([1.65,-1.60,167])
		print('goto [3]:',goals[3])
		navi.goto(goals[3])
		rospy.sleep(2)
		#flog = True
		print(find_id)
		nextarea=2
	elif (find_id == 2 or id == 2):
		os.system('mplayer %s' % musict2_path)
		print('goto [2]:',goals[2])
		navi.goto(goals[2])
		navi.left1()
		navi.straight1()
		os.system('mplayer %s' % music2_path)
        	rospy.sleep(1)
		navi.goto([1.23,-1.32,167])#1.04 0.25
	  	print('goto [mid]:',[1.65,-1.60,167])
		navi.goto([1.65,-1.60,167])
		print('goto [3]:',goals[3])
		navi.goto(goals[3])
		rospy.sleep(2)
		#flog = True
		print(find_id)
		nextarea=2


	elif (find_id==3 or id==3):
		os.system('mplayer %s' % musict3_path)
		navi.goto([1.23,-1.32,167])#1.04 0.25
	  	print('goto [mid]:',[1.65,-1.60,167])
		navi.goto([1.65,-1.60,0])
		print('goto [4]:',goals[4])
		navi.goto(goals[4])
		navi.backward2()
		navi.left2()
		os.system('mplayer %s' % music3_path)
        	rospy.sleep(2)
		print('goto [3]:',goals[3])
		navi.goto(goals[3])
		rospy.sleep(2)
		#flog = True
		print(find_id)
		nextarea=2
		

	elif (find_id==4 or id==4):
		os.system('mplayer %s' % musict4_path)
		navi.goto([1.23,-1.32,167])#1.04 0.25
	  	print('goto [mid]:',[1.65,-1.60,167])
		navi.goto([1.65,-1.60,167])
		print('goto [5]:',goals[5])
		navi.goto(goals[5])
		navi.right2()
		navi.straight2()
		os.system('mplayer %s' % music4_path)
        	rospy.sleep(2)
		print('goto [3]:',goals[3])
		navi.goto(goals[3])
		rospy.sleep(2)
		#flog = True
		print(find_id)
		nextarea=2
		


	elif (find_id==5 or id==5):
		os.system('mplayer %s' % musict5_path)
		navi.goto([1.23,-1.32,167])#1.04 0.25
	  	print('goto [mid]:',[1.65,-1.60,167])
		navi.goto([1.65,-1.60,167])
		print('goto [7]:',goals[7])
		navi.goto(goals[7])
		navi.left3()
		navi.straight3()
		os.system('mplayer %s' % music5_path)
        	rospy.sleep(2)
		#rospy.sleep(1)
		print('goto [6]:',goals[6])
		navi.goto(goals[6])
		rospy.sleep(2)
		#flog = True
		print(find_id)
		nextarea=3
		

	elif (find_id==6 or id==6):
		os.system('mplayer %s' % musict6_path)
		navi.goto([1.23,-1.32,167])#1.04 0.25
	  	print('goto [mid]:',[1.65,-1.60,167])
		navi.goto([1.65,-1.60,167])
		print('goto [8]:',goals[8])
		navi.goto(goals[8])
		navi.backward3()
		navi.right3()
		os.system('mplayer %s' % music6_path)
        	rospy.sleep(2)
		#rospy.sleep(1)
		print('goto [6]:',goals[6])
		navi.goto(goals[6])
		rospy.sleep(2)
		#flog = True
		print(find_id)
		nextarea=3
		


	elif (find_id==7 or id==7):
		os.system('mplayer %s' % musict7_path)
		navi.goto([1.23,-1.32,167])#1.04 0.25
	  	print('goto [mid]:',[1.65,-1.60,167])
		navi.goto([1.65,-1.60,167])
		print('goto [10]:',goals[10])
		navi.goto(goals[10])
		navi.backward4()
		navi.left4()
		os.system('mplayer %s' % music7_path)
        	rospy.sleep(2)
		print('goto [9]:',goals[9])
		navi.goto(goals[9])
		rospy.sleep(2)
		#flog = True
		print(find_id)
		nextarea=4
		


	elif (find_id==8 or id==8):
		os.system('mplayer %s' % musict8_path)
		navi.goto([1.23,-1.32,167])#1.04 0.25
	  	print('goto [mid]:',[1.65,-1.60,167])
		navi.goto([1.65,-1.60,167])
		print('goto [11]:',goals[11])
		navi.goto(goals[11])
		navi.right4()
		navi.straight4()
		os.system('mplayer %s' % music8_path)
        	rospy.sleep(2)
		print('goto [9]:',goals[9])
		navi.goto(goals[9])
		rospy.sleep(2)
		#flog = True
		print(find_id)
		nextarea=4
		


	#else:
		#print('can not find obj!!!!!!!!!!!!!!!!!!!!!!!!!!!!!')
		#print(find_id)
		#os.system('mplayer %s' % musict2_path)
		#print('goto [2]:',goals[2])
		#navi.backward1()
		#navi.right1()
		#navi.goto(goals[2])
		#os.system('mplayer %s' % music2_path)
        	#rospy.sleep(1)
	#navi.goto([1.23,-1.32,0])#1.04 0.25
	#print('goto [mid]:',[1.65,-1.60,0])
	#navi.goto([1.65,-1.60,0])
	#print('goto [3]:',goals[3])
	#navi.goto(goals[3])
	#rospy.sleep(2)
	#flog = True
	#print(find_id)
	if (input == '1'):#2
		#AI_MX.AI()
		'''allow_capture = True
		image_topic = "/usb_cam/image_raw"
		rospy.Subscriber(image_topic,Image,image_callback)
		find_id = ai_result'''
		# 在主函数中设置 image_saved 为 False
    		rospy.set_param('image_saved', False)
		# 订阅图像主题，确保与你的小车摄像头主题一致
		image_topic = "/usb_cam/image_raw"
		print('image_saved  zhu',image_saved)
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
                        find_id = int(chat_with_image(url))
            		print(find_id)
                    except Exception as e:
            		print("上传失败", str(e))
            		find_id = 2
    		else:
                    print("上传失败")
                
		#try:
		#	url = upload_image_to_oss()
		#	print('图片的公开URL: {}'.format(url))

		# 暂停5秒
		

		# 发送图像到 OpenAI 并获取响应
		
		#	find_id = int(chat_with_image(url))
		#	print(find_id)    if(nextarea==2)


		#except Exception as e:
		#	print("上传失败",str(e))
		#	find_id = 2
	if (find_id == 0):
		rospy.sleep(4)
		print(find_id)
	
	if (find_id == 1 or id == 1):
			os.system('mplayer %s' % musict1_path)
			if(nextarea==1):
				print('goto [1]:',goals[1])
				navi.goto(goals[1])
				navi.backward1()
				navi.right1()
				os.system('mplayer %s' % music1_path)
				rospy.sleep(2)
				navi.goto([1.23,-1.32,167])
				navi.goto([1.65,-1.60,167])
				print('goto [3]:',goals[3])
				navi.goto(goals[3])
				rospy.sleep(2)
				#flog = True
				print(find_id)
				nextarea=2
			else:   
				if(nextarea==4):
					print('goto [mid]:',[1.65,-1.60,187])
					navi.goto([1.65,-1.60,187])
					navi.goto([1.23,-1.32,187])
				else:
					print('goto [mid]:',[1.65,-1.60,0])
					navi.goto([1.65,-1.60,0])
					navi.goto([1.23,-1.32,0])
				print('goto [1]:',goals[1])
				navi.goto(goals[1])
				navi.backward1()
				navi.right1()
				os.system('mplayer %s' % music1_path)
				rospy.sleep(2)
				print('goto [0]:',goals[0])
				navi.goto(goals[0])
				rospy.sleep(2)
				#flog = True
				print(find_id)
				nextarea=1
			
			

	elif (find_id == 2 or id == 2):
			os.system('mplayer %s' % musict2_path)
			if(nextarea==1):
				print('goto [2]:',goals[2])
				navi.goto(goals[2])
				navi.left1()
				navi.straight1()
				os.system('mplayer %s' % music2_path)
				rospy.sleep(2)
				navi.goto([1.23,-1.32,0])
				navi.goto([1.65,-1.60,0])
				print('goto [3]:',goals[3])
				navi.goto(goals[3])
				rospy.sleep(2)
				#flog = True
				print(find_id)
				nextarea=2
			else:
				if(nextarea==4):
					print('goto [mid]:',[1.65,-1.60,167])
					navi.goto([1.65,-1.60,167])
					navi.goto([1.23,-1.32,167])
				else:
					print('goto [mid]:',[1.65,-1.60,0])
					navi.goto([1.65,-1.60,0])
					navi.goto([1.23,-1.32,0])
				print('goto [2]:',goals[2])
				navi.goto(goals[2])
				navi.left1()
				navi.straight1()
				os.system('mplayer %s' % music2_path)
				rospy.sleep(2)
			        print('goto [0]:',goals[0])
				navi.goto(goals[0])
				rospy.sleep(2)
				#flog = True
				print(find_id)
				nextarea=1
			
			


	elif (find_id==3 or id==3):
			os.system('mplayer %s' % musict3_path)
			if(nextarea==2):
				print('goto [4]:',goals[4])
				navi.goto(goals[4])
				navi.backward2()
				navi.left2()
				os.system('mplayer %s' % music3_path)
				rospy.sleep(2)
				navi.goto([2.4,-0.85,0])
				navi.goto([1.65,-1.60,0])
				print('goto [6]:',goals[6])
				navi.goto(goals[6])
				rospy.sleep(2)
				#flog = True
				print(find_id)
				nextarea=3
			else:
				if(nextarea==1 or nextarea==4):
					print('goto [mid]:',[1.65,-1.60,167])
					navi.goto([1.65,-1.60,167])
					navi.goto([2.4,-0.85,167])
				else:
					print('goto [mid]:',[1.65,-1.60,0])
					navi.goto([1.65,-1.60,0])
					navi.goto([2.4,-0.85,0])
				print('goto [4]:',goals[4])
				navi.goto(goals[4])
				navi.backward2()
				navi.left2()
				os.system('mplayer %s' % music3_path)
				rospy.sleep(2)
			        print('goto [3]:',goals[3])
				navi.goto(goals[3])
				rospy.sleep(2)
				#flog = True
				print(find_id)
				nextarea=2
			

	elif (find_id==4 or id==4):
			os.system('mplayer %s' % musict4_path)
			if(nextarea==2):
				print('goto [5]:',goals[5])
				navi.goto(goals[5])
				navi.right2()
				navi.straight2()
				os.system('mplayer %s' % music4_path)
				rospy.sleep(2)
				navi.goto([2.4,-0.85,0])
				navi.goto([1.65,-1.60,0])
				print('goto [6]:',goals[6])
				navi.goto(goals[6])
				rospy.sleep(2)
				#flog = True
				print(find_id)
				nextarea=3
			else:
				if(nextarea==1 or nextarea==4):
					print('goto [mid]:',[1.65,-1.60,167])
					navi.goto([1.65,-1.60,167])
					navi.goto([2.4,-0.85,167])
				else:
					print('goto [mid]:',[1.65,-1.60,0])
					navi.goto([1.65,-1.60,0])
					navi.goto([2.4,-0.85,0])
				print('goto [5]:',goals[5])
				navi.goto(goals[5])
				navi.right2()
				navi.straight2()
				os.system('mplayer %s' % music4_path)
				rospy.sleep(2)
			        print('goto [3]:',goals[3])
				navi.goto(goals[3])
				rospy.sleep(2)
				navi.goto([2.1,-1.90,0])
				navi.goto([1.65,-1.60,0])
				#flog = True
				print(find_id)
				nextarea=2
			


	elif (find_id==5 or id==5):
			os.system('mplayer %s' % musict5_path)
			if(nextarea==3):
				print('goto [7]:',goals[7])
				navi.goto(goals[7])
				navi.left3()
				navi.straight3()
				os.system('mplayer %s' % music5_path)
				rospy.sleep(2)
				navi.goto([2.1,-1.90,0])
				navi.goto([1.65,-1.60,0])
				print('goto [9]:',goals[9])
				navi.goto(goals[9])
				rospy.sleep(2)
				#flog = True
			        print(find_id)
				nextarea=4
				
			else:
				if(nextarea==1 or nextarea==4):
					print('goto [mid]:',[1.65,-1.60,167])
					navi.goto([1.65,-1.60,167])
					navi.goto([2.1,-1.90,167])
				else:
					print('goto [mid]:',[1.65,-1.60,0])
					navi.goto([1.65,-1.60,0])
					navi.goto([2.1,-1.90,0])
				navi.goto(goals[7])
				navi.left3()
				navi.straight3()
				os.system('mplayer %s' % music5_path)
				rospy.sleep(2)
				#rospy.sleep(1)
				print('goto [6]:',goals[6])
				navi.goto(goals[6])
				rospy.sleep(2)
				#flog = True
				print(find_id)
				nextarea=3
			


	elif (find_id==6 or id==6):
			os.system('mplayer %s' % musict6_path)
			if(nextarea==3):
				print('goto [8]:',goals[8])
				navi.goto(goals[8])
				navi.backward3()
				navi.right3()
				os.system('mplayer %s' % music6_path)
				rospy.sleep(2)
				navi.goto([2.1,-1.90,0])
				navi.goto([1.65,-1.60,0])
				print('goto [9]:',goals[9])
				navi.goto(goals[9])
				rospy.sleep(2)
				#flog = True
			        print(find_id)
				nextarea=4
			else:
				if(nextarea==1 or nextarea==4):
					print('goto [mid]:',[1.65,-1.60,167])
					navi.goto([1.65,-1.60,167])
					navi.goto([2.1,-1.90,167])
				else:
					print('goto [mid]:',[1.65,-1.60,0])
					navi.goto([1.65,-1.60,0])
					navi.goto([2.1,-1.90,0])
				print('goto [8]:',goals[8])
				navi.goto(goals[8])
				navi.backward3()
				navi.right3()
				os.system('mplayer %s' % music6_path)
				rospy.sleep(2)
				#rospy.sleep(1)
				print('goto [6]:',goals[6])
				navi.goto(goals[6])
				rospy.sleep(2)
				#flog = True
				print(find_id)
				nextarea=3
			


	elif (find_id==7 or id==7):
			os.system('mplayer %s' % musict7_path)
			if(nextarea==4):
				print('goto [10]:',goals[10])
				navi.goto(goals[10])
				navi.backward4()
				navi.left4()
				os.system('mplayer %s' % music7_path)
				rospy.sleep(2)
				navi.goto([0.38,-3.00,350])
				navi.goto([1.65,-1.60,0])
				print('goto [0]:',goals[0])
				navi.goto(goals[0])
				rospy.sleep(2)
				#flog = True
			        print(find_id)
     				nextarea=1
			else:
				if(nextarea==1):
					print('goto [mid]:',[1.65,-1.60,167])
					navi.goto([1.65,-1.60,167])
					navi.goto([0.38,-3.00,167])
				else:
					print('goto [mid]:',[1.65,-1.60,0])
					navi.goto([1.65,-1.60,0])
					navi.goto([0.38,-3.00,0])
				print('goto [10]:',goals[10])
				navi.goto(goals[10])
				navi.backward4()
				navi.left4()
				os.system('mplayer %s' % music7_path)
				rospy.sleep(2)
				#rospy.sleep(1)
				print('goto [9]:',goals[9])
				navi.goto(goals[9])
				rospy.sleep(2)
				#flog = True
				print(find_id)
				nextarea=4


	elif (find_id==8 or id==8):
			os.system('mplayer %s' % musict8_path)
			if(nextarea==4):
				print('goto [11]:',goals[11])
				navi.goto(goals[11])
				navi.right4()
				navi.straight4()
				os.system('mplayer %s' % music8_path)
				rospy.sleep(2)
				navi.goto([0.38,-3.00,350])
				navi.goto([1.65,-1.60,0])
				print('goto [0]:',goals[0])
				navi.goto(goals[0])
				rospy.sleep(2)
				#flog = True
			        print(find_id)
     				nextarea=1
			else:
				
				if(nextarea==1):
					print('goto [mid]:',[1.65,-1.60,167])
					navi.goto([1.65,-1.60,167])
					navi.goto([0.38,-3.00,167])
				else:
					print('goto [mid]:',[1.65,-1.60,0])
					navi.goto([1.65,-1.60,0])
					navi.goto([0.38,-3.00,0])
				print('goto [11]:',goals[11])
				navi.goto(goals[11])
				navi.right4()
				navi.straight4()
				os.system('mplayer %s' % music8_path)
				rospy.sleep(2)
				#rospy.sleep(1)
				print('goto [9]:',goals[9])
				navi.goto(goals[9])
				rospy.sleep(2)
				#flog = True
				print(find_id)
				nextarea=4
			
		
	
	if (input == '1'):#3
		# 在主函数中设置 image_saved 为 False
    		rospy.set_param('image_saved', False)
		# 订阅图像主题，确保与你的小车摄像头主题一致
		image_topic = "/usb_cam/image_raw"
		rospy.Subscriber(image_topic, Image, image_callback)\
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
                        find_id = int(chat_with_image(url))
            		print(find_id)
                    except Exception as e:
            		print("上传失败", str(e))
            		find_id = 2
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
	
	if (find_id == 0):
		rospy.sleep(4)
		print(find_id)
	#rospy.sleep(2)
	if (find_id == 1 or id == 1):
			os.system('mplayer %s' % musict1_path)
			if(nextarea==1):
				print('goto [1]:',goals[1])
				navi.goto(goals[1])
				navi.backward1()
				navi.right1()
				os.system('mplayer %s' % music1_path)
				rospy.sleep(2)
				navi.goto([1.23,-1.32,167])
				navi.goto([1.65,-1.60,167])
				print('goto [3]:',goals[3])
				navi.goto(goals[3])
				rospy.sleep(2)
				#flog = True
				print(find_id)
				nextarea=2
			else:   
				if(nextarea==4):
					print('goto [mid]:',[1.65,-1.60,187])
					navi.goto([1.65,-1.60,187])
					navi.goto([1.23,-1.32,187])
				else:
					print('goto [mid]:',[1.65,-1.60,0])
					navi.goto([1.65,-1.60,0])
					navi.goto([1.23,-1.32,0])
				print('goto [1]:',goals[1])
				navi.goto(goals[1])
				navi.backward1()
				navi.right1()
				os.system('mplayer %s' % music1_path)
				rospy.sleep(2)
				print('goto [0]:',goals[0])
				navi.goto(goals[0])
				rospy.sleep(2)
				#flog = True
				print(find_id)
				nextarea=1
			
			

	elif (find_id == 2 or id == 2):
			os.system('mplayer %s' % musict2_path)
			if(nextarea==1):
				print('goto [2]:',goals[2])
				navi.goto(goals[2])
				navi.left1()
				navi.straight1()
				os.system('mplayer %s' % music2_path)
				rospy.sleep(2)
				navi.goto([1.23,-1.32,0])
				navi.goto([1.65,-1.60,0])
				print('goto [3]:',goals[3])
				navi.goto(goals[3])
				rospy.sleep(2)
				#flog = True
				print(find_id)
				nextarea=2
			else:
				if(nextarea==4):
					print('goto [mid]:',[1.65,-1.60,187])
					navi.goto([1.65,-1.60,187])
					navi.goto([1.23,-1.32,187])
				else:
					print('goto [mid]:',[1.65,-1.60,0])
					navi.goto([1.65,-1.60,0])
					navi.goto([1.23,-1.32,0])
				print('goto [2]:',goals[2])
				navi.goto(goals[2])
				navi.left1()
				navi.straight1()
				os.system('mplayer %s' % music2_path)
				rospy.sleep(2)
			        print('goto [0]:',goals[0])
				navi.goto(goals[0])
				rospy.sleep(2)
				#flog = True
				print(find_id)
				nextarea=1
			
			


	elif (find_id==3 or id==3):
			os.system('mplayer %s' % musict3_path)
			if(nextarea==2):
				print('goto [4]:',goals[4])
				navi.goto(goals[4])
				navi.backward2()
				navi.left2()
				os.system('mplayer %s' % music3_path)
				rospy.sleep(2)
				navi.goto([2.4,-0.85,0])
				navi.goto([1.65,-1.60,0])
				print('goto [6]:',goals[6])
				navi.goto(goals[6])
				rospy.sleep(2)
				#flog = True
				print(find_id)
				nextarea=3
			else:
				if(nextarea==1 or nextarea==4):
					print('goto [mid]:',[1.65,-1.60,167])
					navi.goto([1.65,-1.60,167])
					navi.goto([2.4,-0.85,167])
				else:
					print('goto [mid]:',[1.65,-1.60,0])
					navi.goto([1.65,-1.60,0])
					navi.goto([2.4,-0.85,0])
				print('goto [4]:',goals[4])
				navi.goto(goals[4])
				navi.backward2()
				navi.left2()
				os.system('mplayer %s' % music3_path)
				rospy.sleep(2)
			        print('goto [3]:',goals[3])
				navi.goto(goals[3])
				rospy.sleep(2)
				#flog = True
				print(find_id)
				nextarea=2
			

	elif (find_id==4 or id==4):
			os.system('mplayer %s' % musict4_path)
			if(nextarea==2):
				print('goto [5]:',goals[5])
				navi.goto(goals[5])
				navi.right2()
				navi.straight2()
				os.system('mplayer %s' % music4_path)
				rospy.sleep(2)
				navi.goto([2.4,-0.85,0])
				navi.goto([1.65,-1.60,0])
				print('goto [6]:',goals[6])
				navi.goto(goals[6])
				rospy.sleep(2)
				#flog = True
				print(find_id)
				nextarea=3
			else:
				if(nextarea==1 or nextarea==4):
					print('goto [mid]:',[1.65,-1.60,167])
					navi.goto([1.65,-1.60,167])
					navi.goto([2.4,-0.85,167])
				else:
					print('goto [mid]:',[1.65,-1.60,0])
					navi.goto([1.65,-1.60,0])
					navi.goto([2.4,-0.85,0])
				print('goto [5]:',goals[5])
				navi.goto(goals[5])
				navi.right2()
				navi.straight2()
				os.system('mplayer %s' % music4_path)
				rospy.sleep(2)
			        print('goto [3]:',goals[3])
				navi.goto(goals[3])
				rospy.sleep(2)
				navi.goto([2.1,-1.90,0])
				navi.goto([1.65,-1.60,0])
				#flog = True
				print(find_id)
				nextarea=2
			


	elif (find_id==5 or id==5):
			os.system('mplayer %s' % musict5_path)
			if(nextarea==3):
				print('goto [7]:',goals[7])
				navi.goto(goals[7])
				navi.left3()
				navi.straight3()
				os.system('mplayer %s' % music5_path)
				rospy.sleep(2)
				navi.goto([2.1,-1.90,0])
				navi.goto([1.65,-1.60,0])
				print('goto [9]:',goals[9])
				navi.goto(goals[9])
				rospy.sleep(2)
				#flog = True
			        print(find_id)
				nextarea=4
				
			else:
				if(nextarea==1 or nextarea==4):
					print('goto [mid]:',[1.65,-1.60,187])
					navi.goto([1.65,-1.60,180])
					navi.goto([2.1,-1.90,180])
				else:
					print('goto [mid]:',[1.65,-1.60,0])
					navi.goto([1.65,-1.60,0])
					navi.goto([2.1,-1.90,0])
				navi.goto(goals[7])
				navi.left3()
				navi.straight3()
				os.system('mplayer %s' % music5_path)
				rospy.sleep(2)
				#rospy.sleep(1)
				print('goto [6]:',goals[6])
				navi.goto(goals[6])
				rospy.sleep(2)
				#flog = True
				print(find_id)
				nextarea=3
			


	elif (find_id==6 or id==6):
			os.system('mplayer %s' % musict6_path)
			if(nextarea==3):
				print('goto [8]:',goals[8])
				navi.goto(goals[8])
				navi.backward3()
				navi.right3()
				os.system('mplayer %s' % music6_path)
				rospy.sleep(2)
				navi.goto([2.1,-1.90,0])
				navi.goto([1.65,-1.60,0])
				print('goto [9]:',goals[9])
				navi.goto(goals[9])
				rospy.sleep(2)
				#flog = True
			        print(find_id)
				nextarea=4
			else:
				if(nextarea==1 or nextarea==4):
					print('goto [mid]:',[1.65,-1.60,180])
					navi.goto([1.65,-1.60,180])
					navi.goto([2.1,-1.90,180])
				else:
					print('goto [mid]:',[1.65,-1.60,0])
					navi.goto([1.65,-1.60,0])
					navi.goto([2.1,-1.90,0])
				print('goto [8]:',goals[8])
				navi.goto(goals[8])
				navi.backward3()
				navi.right3()
				os.system('mplayer %s' % music6_path)
				rospy.sleep(2)
				#rospy.sleep(1)
				print('goto [6]:',goals[6])
				navi.goto(goals[6])
				rospy.sleep(2)
				#flog = True
				print(find_id)
				nextarea=3
			


	elif (find_id==7 or id==7):
			os.system('mplayer %s' % musict7_path)
			if(nextarea==4):
				print('goto [10]:',goals[10])
				navi.goto(goals[10])
				navi.backward4()
				navi.left4()
				os.system('mplayer %s' % music7_path)
				rospy.sleep(2)
				navi.goto([0.38,-3.00,350])
				navi.goto([1.65,-1.60,0])
				print('goto [0]:',goals[0])
				navi.goto(goals[0])
				rospy.sleep(2)
				#flog = True
			        print(find_id)
     				nextarea=1
			else:
				if(nextarea==1):
					print('goto [mid]:',[1.65,-1.60,167])
					navi.goto([1.65,-1.60,167])
					navi.goto([0.38,-3.00,167])
				else:
					print('goto [mid]:',[1.65,-1.60,0])
					navi.goto([1.65,-1.60,0])
					navi.goto([0.38,-3.00,0])
				print('goto [10]:',goals[10])
				navi.goto(goals[10])
				navi.backward4()
				navi.left4()
				os.system('mplayer %s' % music7_path)
				rospy.sleep(2)
				#rospy.sleep(1)
				print('goto [9]:',goals[9])
				navi.goto(goals[9])
				rospy.sleep(2)
				#flog = True
				print(find_id)
				nextarea=4


	elif (find_id==8 or id==8):
			os.system('mplayer %s' % musict8_path)
			if(nextarea==4):
				print('goto [11]:',goals[11])
				navi.goto(goals[11])
				navi.right4()
				navi.straight4()
				os.system('mplayer %s' % music8_path)
				rospy.sleep(2)
				navi.goto([0.38,-3.00,350])
				navi.goto([1.65,-1.60,0])
				print('goto [0]:',goals[0])
				navi.goto(goals[0])
				rospy.sleep(2)
				#flog = True
			        print(find_id)
     				nextarea=1
			else:
				
				if(nextarea==1):
					print('goto [mid]:',[1.65,-1.60,167])
					navi.goto([1.65,-1.60,167])
					navi.goto([0.38,-3.00,167])
				else:
					print('goto [mid]:',[1.65,-1.60,0])
					navi.goto([1.65,-1.60,0])
					navi.goto([0.38,-3.00,0])
				print('goto [11]:',goals[11])
				navi.goto(goals[11])
				navi.right4()
				navi.straight4()
				os.system('mplayer %s' % music8_path)
				rospy.sleep(2)
				#rospy.sleep(1)
				print('goto [9]:',goals[9])
				navi.goto(goals[9])
				rospy.sleep(2)
				#flog = True
				print(find_id)
				nextarea=4
			

	if (input == '2'):#4
		#AI_MX.AI()
		# 在主函数中设置 image_saved 为 False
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
                        find_id = int(chat_with_image(url))
            		print(find_id)
                    except Exception as e:
            		print("上传失败", str(e))
            		find_id = 2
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
	
	if (find_id == 0):
		rospy.sleep(4)
		print(find_id)

	if (find_id == 1 or id == 1):
		os.system('mplayer %s' % musict1_path)
		print('goto [mid]:',[1.65,-1.60,0])
		navi.goto([1.65,-1.60,0])
		navi.goto([1.23,-1.32,0])
		print('goto [1]:',goals[1])
		navi.goto(goals[1])
		navi.backward1()
		navi.right1()
		os.system('mplayer %s' % music1_path)
        	rospy.sleep(1)
		#flog = True
		navi.goto([1.23,-1.32,0])#1.04 0.25
		print('goto [mid]:',[1.65,-1.60,0])
		navi.goto([1.65,-1.60,0])
		

	elif (find_id == 2 or id == 2):
		os.system('mplayer %s' % musict2_path)
		print('goto [mid]:',[1.65,-1.60,0])
		navi.goto([1.65,-1.60,0])
		navi.goto([1.23,-1.32,0])
		print('goto [2]:',goals[2])
		navi.goto(goals[2])
		navi.left1()
		navi.straight1()
		os.system('mplayer %s' % music2_path)
        	rospy.sleep(1)
		navi.goto([1.23,-1.32,0])#1.04 0.25
	  	print('goto [mid]:',[1.65,-1.60,0])
		navi.goto([1.65,-1.60,0])
		


	elif (find_id==3 or id==3):
		os.system('mplayer %s' % musict3_path)
		print('goto [mid]:',[1.65,-1.60,0])
		navi.goto([1.65,-1.60,0])
		navi.goto([2.4,-0.85,0])
		print('goto [4]:',goals[4])
		navi.goto(goals[4])
		navi.backward2()
		navi.left2()
		os.system('mplayer %s' % music3_path)
        	rospy.sleep(2)
		navi.goto([2.4,-0.85,0])
		print('goto [mid]:',[1.65,-1.60,0])
		navi.goto([1.65,-1.60,0])

	elif (find_id==4 or id==4):
		os.system('mplayer %s' % musict4_path)
		print('goto [mid]:',[1.65,-1.60,0])
		navi.goto([1.65,-1.60,0])
		navi.goto([2.4,-0.85,0])
		print('goto [5]:',goals[5])
		navi.goto(goals[5])
		navi.right2()
		navi.straight2()
		os.system('mplayer %s' % music4_path)
        	rospy.sleep(2)
		navi.goto([2.4,-0.85,0])
		print('goto [mid]:',[1.65,-1.60,0])
		navi.goto([1.65,-1.60,0])


	elif (find_id==5 or id==5):
		os.system('mplayer %s' % musict5_path)
		print('goto [mid]:',[1.65,-1.60,0])
		navi.goto([1.65,-1.60,0])
  		navi.goto([2.1,-1.90,0])
		print('goto [7]:',goals[7])
		navi.goto(goals[7])
		navi.left3()
		navi.straight3()
		os.system('mplayer %s' % music5_path)
        	rospy.sleep(2)
		navi.goto([2.1,-1.90,0])	
		print('goto [mid]:',[1.65,-1.60,0])
		navi.goto([1.65,-1.60,0])


	elif (find_id==6 or id==6):
		os.system('mplayer %s' % musict6_path)
		print('goto [mid]:',[1.65,-1.60,0])
		navi.goto([1.65,-1.60,0])
		navi.goto([2.1,-1.90,0])
		print('goto [8]:',goals[8])
		navi.goto(goals[8])
		navi.backward3()
		navi.right3()
		os.system('mplayer %s' % music6_path)
        	rospy.sleep(2)
		navi.goto([2.1,-1.90,0])	
		print('goto [mid]:',[1.65,-1.60,0])
		navi.goto([1.65,-1.60,0])


	elif (find_id==7 or id==7):
		os.system('mplayer %s' % musict7_path)
		if(nextarea==4):
			print('goto [10]:',goals[10])
			navi.goto(goals[10])
			navi.backward4()
			navi.left4()
			os.system('mplayer %s' % music7_path)
			rospy.sleep(2)
		else:
			print('goto [mid]:',[1.65,-1.60,0])
			navi.goto([1.65,-1.60,0])
			navi.goto([0.38,-3.00,350])
			print('goto [10]:',goals[10])
			navi.goto(goals[10])
			navi.backward4()
			navi.left4()
			os.system('mplayer %s' % music7_path)
			rospy.sleep(2)
		
		


	elif (find_id==8 or id==8):
		os.system('mplayer %s' % musict8_path)
		if(nextarea==4):
			print('goto [11]:',goals[11])
			navi.goto(goals[11])
			navi.right4()
			navi.straight4()
			os.system('mplayer %s' % music8_path)
			rospy.sleep(2)
		else:
			print('goto [mid]:',[1.65,-1.60,0])
			navi.goto([1.65,-1.60,0])
			navi.goto([0.38,-3.00,350])
			print('goto [11]:',goals[11])
			navi.goto(goals[11])
			navi.right4()
			navi.straight4()
			os.system('mplayer %s' % music8_path)
			rospy.sleep(2)
			
			


	print('goto [mid]:',[0.040,-3.10,361])
	navi.goto([0.38,-3.00,361])
	print('goto [12]:',goals[12])
	#navi.goto(goals[12])
	rospy.sleep(3)
	navi.backwardlast()
	navi.rightlast()
	os.system('mplayer %s' % musictend_path)

    while not rospy.is_shutdown():
        r.sleep()

