#!/usr/bin/env python2
# -*- coding: utf-8 -*-
import rospy
import math
import actionlib
import serial
import time
from std_msgs.msg import String
from actionlib_msgs.msg import *
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist, Point
from tf_conversions import transformations
from math import pi
from ar_track_alvar_msgs.msg import AlvarMarkers
import sys
import os
reload(sys)
sys.setdefaultencoding('utf-8')

# 串口初始化
serialPort = "/dev/shoot"
baudRate = 9600
ser = serial.Serial(port=serialPort, baudrate=baudRate, parity="N", bytesize=8, stopbits=1)

# 全局变量和阈值
Yaw_th = 0.0045
flog0 = None
flog1 = None
flog = 0
first_point_template_matching = True
third_point_qr_code_recognition = True

class NavigationDemo:
    def __init__(self):
        self.set_pose_pub = rospy.Publisher('/initialpose', PoseWithCovarianceStamped, queue_size=5)
        self.move_base = actionlib.SimpleActionClient("move_base", MoveBaseAction)
        self.move_base.wait_for_server(rospy.Duration(60))
        self.find_sub = rospy.Subscriber('/object_position', Point, self.find_cb)
        self.sub = rospy.Subscriber('/ar_pose_marker', AlvarMarkers, self.ar_cb)
        self.pub = rospy.Publisher("/cmd_vel", Twist, queue_size=1000)
        self.shooting = False

    def ar_cb(self, data):
        global flog
        for marker in data.markers:
            if marker.id == 0 and flog == 2:
                ar_x = marker.pose.pose.position.x
                ar_x_abs = abs(ar_x)
                if ar_x_abs >= Yaw_th:
                    msg = Twist()
                    msg.angular.z = -1.5 * ar_x
                    self.pub.publish(msg)
                elif ar_x_abs < Yaw_th:
                    self.shoot()
            elif marker.id == 1 and flog == 4:  # 处理第三个点的二维码识别和发射
                ar_x = marker.pose.pose.position.x
                ar_x_abs = abs(ar_x)
                if ar_x_abs >= Yaw_th:
                    msg = Twist()
                    msg.angular.z = -1.5 * ar_x
                    self.pub.publish(msg)
                elif ar_x_abs < Yaw_th:
                    self.shoot()

    def find_cb(self, data):
        global flog0, flog1, flog
        point_msg = data
        flog0 = point_msg.x - 320
        flog1 = abs(flog0)
        if abs(flog1) > 0.5:
            msg = Twist()
            msg.angular.z = -0.01 * flog0
            self.pub.publish(msg)
        elif abs(flog1) <= 0.5 and not self.shooting:
            self.shoot()
            flog = 1

    def shoot(self):
        self.shooting = True
        ser.write(b'\x55\x01\x12\x00\x00\x00\x01\x69')
        time.sleep(0.5)
        ser.write(b'\x55\x01\x11\x00\x00\x00\x01\x68')
        rospy.loginfo("Shooting executed")
        self.shooting = False

    def set_pose(self, p):
        x, y, th = p
        pose = PoseWithCovarianceStamped()
        pose.header.stamp = rospy.Time.now()
        pose.header.frame_id = 'map'
        pose.pose.pose.position.x = x
        pose.pose.pose.position.y = y
        q = transformations.quaternion_from_euler(0.0, 0.0, th / 180.0 * pi)
        pose.pose.pose.orientation.x = q[0]
        pose.pose.pose.orientation.y = q[1]
        pose.pose.pose.orientation.z = q[2]
        pose.pose.pose.orientation.w = q[3]
        self.set_pose_pub.publish(pose)

    def goto(self, p):
        rospy.loginfo("Going to %s" % p)
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = 'map'
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x = p[0]
        goal.target_pose.pose.position.y = p[1]
        q = transformations.quaternion_from_euler(0.0, 0.0, p[2] / 180.0 * pi)
        goal.target_pose.pose.orientation.x = q[0]
        goal.target_pose.pose.orientation.y = q[1]
        goal.target_pose.pose.orientation.z = q[2]
        goal.target_pose.pose.orientation.w = q[3]
        self.move_base.send_goal(goal)
        self.move_base.wait_for_result(rospy.Duration(60))

    def start_template_matching(self):
        global flog, first_point_template_matching
        rospy.loginfo("Starting template matching")
        flog = 2  # 设置flog为2，启动模板匹配逻辑
        first_point_template_matching = False  # 标记为已完成模板匹配

    def start_qr_code_recognition(self):
        global flog, third_point_qr_code_recognition
        rospy.loginfo("Starting QR code recognition")
        flog = 4  # 设置flog为3，启动二维码识别逻辑
        third_point_qr_code_recognition = False  # 标记为已完成二维码识别

    def cancel(self):
        self.move_base.cancel_all_goals()
        return True

if __name__ == "__main__":
    rospy.init_node('navigation_move', anonymous=True)
    goalListX = rospy.get_param('~goalListX', '2.0, 2.0, 2.0')
    goalListY = rospy.get_param('~goalListY', '2.0, 4.0, 6.0')
    goalListYaw = rospy.get_param('~goalListYaw', '0, 90.0, 0')

    goals = [[float(x), float(y), float(yaw)] for (x, y, yaw) in zip(goalListX.split(","), goalListY.split(","), goalListYaw.split(","))]
    print('Please 1 to continue: ')
    raw_input()  # 等待用户输入以继续
    r = rospy.Rate(1)
    r.sleep()
    navi = NavigationDemo()
    flog = 0

    # 导航到第一个点并进行模板匹配
#    navi.goto(goals[0])
#    rospy.sleep(2)
    navi.start_template_matching()

    # 导航到第三个点并进行二维码识别和射击
    if len(goals) > 1:
#        navi.goto(goals[2])
#        rospy.sleep(2)
        navi.start_qr_code_recognition()

    while not rospy.is_shutdown():
        r.sleep()
