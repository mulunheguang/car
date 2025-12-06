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
from tf_transformations import transformations
from math import pi
from ar_track_alvar_msgs.msg import AlvarMarkers
import sys
import os

# 设置默认编码
reload(sys)
sys.setdefaultencoding('utf-8')

# 串口配置
SERIAL_DEVICE = "/dev/shoot"
BAUD_RATE = 9600
serial_connection = serial.Serial(
    port=SERIAL_DEVICE,
    baudrate=BAUD_RATE,
    parity=serial.serialutil.PARITY_NONE,
    bytesize=serial.EIGHTBITS,
    stopbits=serial.STOPBITS_ONE
)

# 全局阈值及状态变量
YAW_THRESHOLD = 0.0045
status_flag = 0
flog0 = None
flog1 = None
is_first_template_matched = True
is_third_qr_recognized = True

class RobotNavigator:
    def __init__(self):
        self.pose_publisher = rospy.Publisher('/initialpose', PoseWithCovarianceStamped, queue_size=5)
        self.move_base_client = actionlib.SimpleActionClient("move_base", MoveBaseAction)
        self.move_base_client.wait_for_server(rospy.Duration(60))
        
        self.object_subscriber = rospy.Subscriber('/object_position', Point, self.object_callback)
        self.ar_marker_subscriber = rospy.Subscriber('/ar_pose_marker', AlvarMarkers, self.ar_marker_callback)
        self.cmd_vel_publisher = rospy.Publisher("/cmd_vel", Twist, queue_size=1000)
        
        self.is_shooting = False

    def ar_marker_callback(self, markers):
        global status_flag
        for marker in markers.markers:
            if marker.id in [0, 3]:
                if (marker.id == 0 and status_flag == 2) or (marker.id == 3 and status_flag == 3):
                    ar_x = marker.pose.pose.position.x
                    ar_x_abs = abs(ar_x)
                    twist_msg = Twist()
                    
                    if ar_x_abs >= YAW_THRESHOLD:
                        twist_msg.angular.z = -1.5 * ar_x
                        self.cmd_vel_publisher.publish(twist_msg)
                    else:
                        self.trigger_shoot()

    def object_callback(self, point):
        global flog0, flog1, status_flag
        delta_x = point.x - 320
        flog0 = delta_x
        flog1 = abs(flog0)
        
        if flog1 > 0.5:
            twist = Twist()
            twist.angular.z = -0.01 * flog0
            self.cmd_vel_publisher.publish(twist)
        elif flog1 <= 0.5 and not self.is_shooting:
            self.trigger_shoot()
            status_flag = 1

    def trigger_shoot(self):
        self.is_shooting = True
        shoot_command_1 = b'\x55\x01\x12\x00\x00\x00\x01\x69'
        shoot_command_2 = b'\x55\x01\x11\x00\x00\x00\x01\x68'
        try:
            serial_connection.write(shoot_command_1)
            time.sleep(0.1)
            serial_connection.write(shoot_command_2)
            rospy.loginfo("执行射击操作")
        except serial.SerialException as e:
            rospy.logerr("串口通信错误: %s", e)
        finally:
            self.is_shooting = False

    def set_initial_pose(self, position):
        x, y, theta_deg = position
        initial_pose = PoseWithCovarianceStamped()
        initial_pose.header.stamp = rospy.Time.now()
        initial_pose.header.frame_id = 'map'
        initial_pose.pose.pose.position.x = x
        initial_pose.pose.pose.position.y = y
        
        q = transformations.quaternion_from_euler(0.0, 0.0, math.radians(theta_deg))
        initial_pose.pose.pose.orientation.x = q[0]
        initial_pose.pose.pose.orientation.y = q[1]
        initial_pose.pose.pose.orientation.z = q[2]
        initial_pose.pose.pose.orientation.w = q[3]
        
        self.pose_publisher.publish(initial_pose)

    def navigate_to_goal(self, goal_coords):
        rospy.loginfo("导航到目标: %s", goal_coords)
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = 'map'
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x = goal_coords[0]
        goal.target_pose.pose.position.y = goal_coords[1]
        
        q = transformations.quaternion_from_euler(0.0, 0.0, math.radians(goal_coords[2]))
        goal.target_pose.pose.orientation.x = q[0]
        goal.target_pose.pose.orientation.y = q[1]
        goal.target_pose.pose.orientation.z = q[2]
        goal.target_pose.pose.orientation.w = q[3]
        
        self.move_base_client.send_goal(goal)
        self.move_base_client.wait_for_result(rospy.Duration(60))

    def activate_template_matching(self):
        global status_flag, is_first_template_matched
        rospy.loginfo("启动模板匹配")
        status_flag = 2
        is_first_template_matched = False

    def activate_qr_recognition(self):
        global status_flag, is_third_qr_recognized
        rospy.loginfo("启动二维码识别")
        status_flag = 3
        is_third_qr_recognized = False

    def cancel_all_goals(self):
        self.move_base_client.cancel_all_goals()
        return True

if __name__ == "__main__":
    rospy.init_node('navigation_node', anonymous=True)
    
    goal_x = rospy.get_param('~goalListX', '2.0, 2.0, 2.0')
    goal_y = rospy.get_param('~goalListY', '2.0, 4.0, 6.0')
    goal_yaw = rospy.get_param('~goalListYaw', '0, 90.0, 0')
    
    goals = [
        [float(x), float(y), float(yaw)] 
        for x, y, yaw in zip(goal_x.split(","), goal_y.split(","), goal_yaw.split(","))
    ]
    
    raw_input('请输入1以继续: ')
    rospy.sleep(1)
    
    navigator = RobotNavigator()
    status_flag = 0
    
    # 启动模板匹配
    # navigator.navigate_to_goal(goals[0])
    # rospy.sleep(2)
    navigator.activate_template_matching()
    
    # 启动二维码识别和射击
    if len(goals) > 1:
        # navigator.navigate_to_goal(goals[2])
        # rospy.sleep(2)
        navigator.activate_qr_recognition()
    
    rate = rospy.Rate(1)
    while not rospy.is_shutdown():
        rate.sleep()
