#!/usr/bin/env python2
# -*- coding:utf-8 -*-
from re import S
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
import math
from math import sin, cos, pi
from std_msgs.msg import String
from geometry_msgs.msg import Point

from ar_track_alvar_msgs.msg import AlvarMarkers
from ar_track_alvar_msgs.msg import AlvarMarker
import os
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from capture_and_upload import image_callback
from cv_bridge import CvBridge
from shuzi import chat_with_image,upload_image_to_oss
from wenzi import chat_with_image1,upload_image_to_oss1
from shangchuan import riddle_to_number
from sensor_msgs.msg import Image
from imagenb import imagenb

from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import requests
import tf
from tf import transformations
from tf.transformations import quaternion_from_euler
import numpy as np
import threading
from xfyun_asr import XfyunASR

id = 0
find_id_3 = 0
image_saved = False
ai_result = None
allow_capture = True
bridge = CvBridge()
flog = False
NAV_END = None
operator = None
OPERATOR_ZH_MAP = {
  'add':'加法',
  'sub':'减法',
  'mul':'乘法',
  'div':'除法'

}

OPERATOR_ZH = {
  '+':'加',
  '-':'减',
  '*':'乘',
  '/':'除'

}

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



# 在全局变量区域下方添加
def ar_cb(data):
    global id
    for marker in data.markers:
        id = marker.id  # 更新AR标记ID

def find_cb(data):
    global find_id_3
    point_msg = data
    #映射逻辑
    if 1 <= point_msg.z <= 11:
        find_id_3 = 1
    elif 12 <= point_msg.z <= 20:
        find_id_3 = 2
    elif 21 <= point_msg.z <= 30:
        find_id_3 = 3
    elif 31 <= point_msg.z <= 40:
        find_id_3 = 4
    elif 81 <= point_msg.z <= 91 or 41 <= point_msg.z <= 50:
        find_id_3 = 5
    elif 51 <= point_msg.z <= 60:
        find_id_3 = 6
    elif 61 <= point_msg.z <= 70:
        find_id_3 = 7
    elif 71 <= point_msg.z <= 80:
        find_id_3 = 8
    else:
        find_id_3 = 0


def reset_ids(navigator):
    global id,find_id_3
    id=0
    find_id_3=0
    navigator.current_id=0
    navigator.detect_id=0
    navigator.large_model_id="0"
   


class SensorFusionEKF:
    def __init__(self):
        # 状态向量 [x, y, theta, vx, vy, omega]
        self.state = np.zeros(6)
        self.P = np.eye(6) * 0.1  # 协方差矩阵
        self.Q = np.diag([0.01, 0.01, 0.01, 0.1, 0.1, 0.1])  # 过程噪声
        self.R_tf = np.diag([0.1, 0.1, 0.05])  # TF位姿噪声
        self.R_imu = np.array([[0.02]])  # IMU朝向噪声
        self.R_laser = np.diag([0.08, 0.08])  # 雷达位置噪声
        self.initialized = False
        self.last_time = None
        self.state_lock = threading.Lock()
        

        # 滤波结果发布器
        self.filtered_pose_pub = rospy.Publisher('/filtered_pose', PoseWithCovarianceStamped, queue_size=5)

    
    def initialize(self, x, y, theta, time_now):
        with self.state_lock:
            self.state[0:3] = [x, y, theta]
            self.initialized = True
            self.last_time = time_now

    def predict(self, time_now):
        with self.state_lock:
            if not self.initialized: return

            dt = (time_now - self.last_time).to_sec()
            if dt <= 0 or dt > 1.0:
                self.last_time = time_now
                return

            # 非线性预测
            x, y, theta, vx, vy, omega = self.state
            self.state[0] = x + (vx * cos(theta) - vy * sin(theta)) * dt
            self.state[1] = y + (vx * sin(theta) + vy * cos(theta)) * dt
            self.state[2] = self._normalize_angle(theta + omega * dt)

            # 雅可比矩阵
            F = np.eye(6)
            F[0, 2] = (-vx * sin(theta) - vy * cos(theta)) * dt
            F[0, 3] = cos(theta) * dt
            F[0, 4] = -sin(theta) * dt
            F[1, 2] = (vx * cos(theta) - vy * sin(theta)) * dt
            F[1, 3] = sin(theta) * dt
            F[1, 4] = cos(theta) * dt
            F[2, 5] = dt

            self.P = np.dot(F, np.dot(self.P, F.T)) + self.Q * dt
            self.last_time = time_now
            self._ensure_numerical_stability()

    def update_tf_pose(self, x, y, theta):
        with self.state_lock:
            if not self.initialized: return

            # 检测异常测量值
            pos_diff = np.sqrt((x - self.state[0]) ** 2 + (y - self.state[1]) ** 2)
            angle_diff = abs(self._normalize_angle(theta - self.state[2]))

            if pos_diff > 0.3 or angle_diff > 0.5:
                temp_R = self.R_tf * 3.0
            else:
                temp_R = self.R_tf

            # 更新步骤
            z = np.array([x, y, theta])
            H = np.zeros((3, 6))
            H[0:3, 0:3] = np.eye(3)

            y = z - np.dot(H, self.state)
            y[2] = self._normalize_angle(y[2])

            S = np.dot(H, np.dot(self.P, H.T)) + temp_R
            K = np.dot(self.P, np.dot(H.T, np.linalg.inv(S)))

            self.state = self.state + np.dot(K, y)
            self.P = np.dot((np.eye(6) - np.dot(K, H)), self.P)
            self._ensure_numerical_stability()

    def update_laser_position(self, x_corr, y_corr, confidence=1.0):
        with self.state_lock:
            if not self.initialized: return

            # 雷达测量噪声根据置信度调整
            temp_R = self.R_laser / max(0.1, confidence)

            # 异常值检测
            pos_diff = np.sqrt((x_corr - self.state[0]) ** 2 + (y_corr - self.state[1]) ** 2)
            if pos_diff > 0.3: return

            # 更新步骤
            z = np.array([x_corr, y_corr])
            H = np.zeros((2, 6))
            H[0:2, 0:2] = np.eye(2)

            y = z - np.dot(H, self.state)
            S = np.dot(H, np.dot(self.P, H.T)) + temp_R
            K = np.dot(self.P, np.dot(H.T, np.linalg.inv(S)))
            self.state = self.state + np.dot(K, y)
            self.P = np.dot((np.eye(6) - np.dot(K, H)), self.P)
            self._ensure_numerical_stability()

    def get_state(self):
        with self.state_lock:
            return self.state.copy()

    def get_pose(self):
        with self.state_lock:
            return self.state[0], self.state[1], self.state[2]

    def get_velocity(self):
        with self.state_lock:
            return self.state[3], self.state[4], self.state[5]

    def _normalize_angle(self, angle):
        while angle > pi: angle -= 2.0 * pi
        while angle < -pi: angle += 2.0 * pi
        return angle

    def _ensure_numerical_stability(self):
        self.P = (self.P + self.P.T) / 2.0
        for i in range(6):
            if self.P[i, i] < 1e-6:
                self.P[i, i] = 1e-6
            elif self.P[i, i] > 100.0:
                self.P[i, i] = 100.0
        self.state[2] = self._normalize_angle(self.state[2])



class Navigator:
    def __init__(self):
        # 发布初始位姿
        self.pose_pub = rospy.Publisher('/initialpose', PoseWithCovarianceStamped, queue_size=5)
        # 订阅物体位置
        #self.obj_pos_sub = rospy.Subscriber('/object_position', Point, self.handle_object_position)
        # 订阅AR标记
        #self.ar_subscriber = rospy.Subscriber('/ar_pose_marker', AlvarMarkers, self.handle_ar_markers)
        # 初始化动作客户端
        self.move_client = actionlib.SimpleActionClient("move_base", MoveBaseAction)
        self.move_client.wait_for_server(rospy.Duration(60))
        self.speech_cmd_sub = rospy.Subscriber('/task_command', String, self.handle_speech_command)
        self.speech_pub = rospy.Publisher('/speech/output', String, queue_size=10)
        self.operation = None

        # 添加语音识别相关属性
        self.final_goal = None
        self.final_goal_name = None

        # 添加语音TTS发布器
        self.speech_pub = rospy.Publisher('/speech/output', String, queue_size=10)
        self.tts_pub = rospy.Publisher('/voiceWords', String, queue_size=10)
        # 当前检测到的标记ID
        self.current_id = 0
        # 检测到的物体ID
        self.detect_id = 0
        self.large_model_id = 0

        

        self.use_pid = rospy.get_param('~use_pid', True)
        self.cmd_vel_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=10)
        #self.large_model_id_sub = rospy.Subscriber('/large_model_id', String, self.handle_large_model_id)
        # PID控制参数
        self.w_kp = 0.5  # 线性运动比例系数
        self.w_ki = 0.005  # 线性运动积分系数
        self.w_kd = 0.006  # 线性运动微分系数
        self.p_kp = -4  # 角度控制比例系数
        self.p_ki = 0  # 角度控制积分系数
        self.p_kd = -3  # 角度控制微分系数

        # 误差记录
        self.w_e_all = 0  # 线性累积误差
        self.w_last_e = 0  # 线性上次误差
        self.p_e_all = 0  # 角度累积误差
        self.p_last_e = 0  # 角度上次误差

        # 雷达数据
        self.x_f = 0.0  # 前方距离
        self.x_b = 0.0  # 后方距离
        self.y_l = 0.0  # 左侧距离
        self.y_r = 0.0  # 右侧距离
        self.yaw = 0.0  # 当前偏航角

        # 订阅雷达数据
        self.laser_sub = rospy.Subscriber('/scan_filtered', LaserScan, self.handle_laserscan, queue_size=7)

        # 初始化TF监听器
        self.tf_listener = tf.TransformListener()
        
    # 在Navigator类的__init__方法中添加
    def new_init(self, *args, **kwargs):
        original_init(self, *args, **kwargs)
        self.ekf = SensorFusionEKF()
        self.target_trackers = {}
        self.cmd_vel_sub = rospy.Subscriber('/cmd_vel', Twist, self.cmd_vel_callback, queue_size=1)
        self.imu_sub = rospy.Subscriber('/imu/data', Imu, self.imu_callback, queue_size=10)
        self.filtered_x_f = 0.0
        self.filtered_x_b = 0.0
        self.filtered_y_l = 0.0
        self.filtered_y_r = 0.0
        self.laser_filter_alpha = 0.3
        self.tf_broadcaster = tf.TransformBroadcaster()

    def _update_ekf_with_laser(self):
        """使用激光雷达数据更新EKF状态估计"""
        if not hasattr(self, 'ekf') or not self.ekf.initialized:
            return

        try:
            # 获取机器人当前位置和朝向
            robot_x, robot_y, robot_theta = self.ekf.get_pose()

            # 计算四个方向在地图坐标系中的单位向量
            forward_vec = [np.cos(robot_theta), np.sin(robot_theta)]
            right_vec = [np.cos(robot_theta + np.pi / 2), np.sin(robot_theta + np.pi / 2)]

            # 计算四个方向上障碍物的位置
            positions = []
            confidences = []

            # 前方障碍物
            if 0.2 < self.filtered_x_f < 5.0:  # 过滤不可靠的距离
                x = robot_x + forward_vec[0] * self.filtered_x_f
                y = robot_y + forward_vec[1] * self.filtered_x_f
                positions.append((x, y))
                confidences.append(min(1.0, 1.0 / max(1.0, self.filtered_x_f)))

            # 后方障碍物
            if 0.2 < self.filtered_x_b < 5.0:
                x = robot_x - forward_vec[0] * self.filtered_x_b
                y = robot_y - forward_vec[1] * self.filtered_x_b
                positions.append((x, y))
                confidences.append(min(1.0, 1.0 / max(1.0, self.filtered_x_b)))

            # 左侧障碍物
            if 0.2 < self.filtered_y_l < 5.0:
                x = robot_x - right_vec[0] * self.filtered_y_l
                y = robot_y - right_vec[1] * self.filtered_y_l
                positions.append((x, y))
                confidences.append(min(1.0, 1.0 / max(1.0, self.filtered_y_l)))

            # 右侧障碍物
            if 0.2 < self.filtered_y_r < 5.0:
                x = robot_x + right_vec[0] * self.filtered_y_r
                y = robot_y + right_vec[1] * self.filtered_y_r
                positions.append((x, y))
                confidences.append(min(1.0, 1.0 / max(1.0, self.filtered_y_r)))

            # 更新EKF
            for i, (x, y) in enumerate(positions):
                self.ekf.update_laser_position(x, y, confidences[i])

        except Exception as e:
            rospy.logwarn("更新EKF失败: %s", e)

    def ar_callback(msg):
        global object_vision, task_vision, ar_sign  # 添加ar_sign为全局变量
        ar_sign = 0
        if len(msg.markers):
            print("----------------------------------ar")
            print(msg.markers[0].id)
            task_vision = msg.markers[0].id
            ar_sign = 1

    def ai_callback(msg):
        global object_vision, task_vision, ai_sign  # 添加ai_sign为全局变量
        if (msg.data):
            print("++++++++++++++++++++++++++++++++++++ai")
            print("ai回复", msg.data)
            task_vision = msg.data
            ai_sign = 1

   

#发布语音播报消息
    def voice_publisher(self,message):
      msg = String(data = message)
      self.tts_pub.publish(msg)
      print("发布语音:%s"%msg.data)

    def handle_speech_command(self):
      '''在程序启动时处理语音命令，确定最终目标点'''
      rospy.loginfo("请通过语音指定最终目标点(11/12/13)...")

    # 初始化讯飞语音识别
      asr = XfyunASR(
          app_id="bab7bff7",
          api_key="7821216a2e260271e47415b2074aa1b3",
          api_secret="OWM5NTkyODZjMjk1ZTA5YjgyZmY5ZmZm"
      )
    
    # 定义有效运算符列表和终点列表
      VALID_OPERATIONS = {"add", "sub", "mul", "div"}
      VALID_TERMINALS = {11, 12, 13}
      
    
      for attempt in range(3):
          terminal, operation = asr.recognize()
          rospy.loginfo("语音识别结果: 终点={}, 操作={}".format(terminal, operation))

        # 校验终点有效性
          is_terminal_valid = terminal in VALID_TERMINALS
        
        # 校验运算符有效性
          is_operation_valid = operation is not None and operation.lower() in VALID_OPERATIONS
        
        # 处理运算符无效的情况
          if not is_operation_valid:
              rospy.logwarn("无效运算符,请重新输入")
        
        # 处理终点无效的情况
          if not is_terminal_valid:
              rospy.logwarn("无效终点,请重新输入")
        
        # **仅当终点和运算符同时有效时才退出循环**
          if is_terminal_valid and is_operation_valid:
              self.final_goal = terminal
              self.operation = operation.lower()
              self.final_goal_name ="终点{terminal}"
              rospy.loginfo("确定最终导航目标:{}, 操作:{}".format(self.final_goal_name, self.operation))
              return self.final_goal, self.operation
          else:
              rospy.loginfo("尝试 {}/3 失败，继续重试...".format(attempt+1))
              

    # 所有尝试失败，使用默认值
      rospy.loginfo("多次尝试未识别到有效终点和运算符，请手动输入")
      self.final_goal = int(raw_input("手动输入终点（11，12，13）"))
      self.operation = raw_input("手动输入运算符（add，sub，mul，div）")
    
      return self.final_goal, self.operation

    def handle_laserscan(self, scan):
        if len(scan.ranges) >= 720:
            angle_resolution = 0.5

            # 获取原始数据
            raw_x_f = self.get_valid_distance(scan, 360, 1, angle_resolution)
            raw_x_b = self.get_valid_distance(scan, 0, 1, angle_resolution)
            raw_y_l = self.get_valid_distance(scan, 540, -1, angle_resolution)
            raw_y_r = self.get_valid_distance(scan, 180, 1, angle_resolution)

            # 更新原始数据
            self.x_f = raw_x_f
            self.x_b = raw_x_b
            self.y_l = raw_y_l
            self.y_r = raw_y_r

            # 低通滤波 - 提高alpha值使新数据权重更大
            if not hasattr(self, 'filtered_x_f'):
                self.filtered_x_f = raw_x_f
                self.filtered_x_b = raw_x_b
                self.filtered_y_l = raw_y_l
                self.filtered_y_r = raw_y_r
                self.laser_filter_alpha = 0.5  # 增大alpha值提高响应速度
            else:
                alpha = getattr(self, 'laser_filter_alpha', 0.5)
                self.filtered_x_f = alpha * raw_x_f + (1 - alpha) * self.filtered_x_f
                self.filtered_x_b = alpha * raw_x_b + (1 - alpha) * self.filtered_x_b
                self.filtered_y_l = alpha * raw_y_l + (1 - alpha) * self.filtered_y_l
                self.filtered_y_r = alpha * raw_y_r + (1 - alpha) * self.filtered_y_r

            # 更新EKF
            if hasattr(self, '_update_ekf_with_laser'):
                try:
                    self._update_ekf_with_laser()
                except Exception as e:
                    rospy.logwarn("EKF更新失败: %s", e)

    def get_valid_distance(self, scan, start_index, direction, angle_resolution):
        import math
        max_search = 60  # 限制搜索范围
        for i in range(max_search):
            index = (start_index + i * direction) % len(scan.ranges)
            if scan.ranges[index] != float('inf') and scan.ranges[index] > 0.02:
                distance = scan.ranges[index]
                angle = math.radians(i * angle_resolution)
                return distance * math.cos(angle)
        return 10.0  # 无障碍物

    def w_pid_cal(self, target, dis):

        e = dis - target
        self.w_e_all += e
        # 限制积分项
        self.w_e_all = max(min(self.w_e_all, 10), -10)
        pid = self.w_kp * e + self.w_ki * self.w_e_all + self.w_kd * (e - self.w_last_e)
        self.w_last_e = e
        return pid

    def p_pid_cal(self, target, pose):

        true_pose = (pose / math.pi * 180.0 + 180.0) % 360
        if target == 0:
            if 0 < true_pose < 180:
                target = 0
            if 180 < true_pose < 360:
                target = 360
        e = true_pose - target
        self.p_e_all += e
        pid = self.p_kp * e + self.p_ki * self.p_e_all + self.p_kd * (e - self.p_last_e)
        self.p_last_e = e
        return pid

    def publish_initial_pose(self, x, y, yaw_deg):
        pose_msg = PoseWithCovarianceStamped()
        pose_msg.header.stamp = rospy.Time.now()
        pose_msg.header.frame_id = 'map'
        pose_msg.pose.pose.position.x = x
        pose_msg.pose.pose.position.y = y
        quaternion = quaternion_from_euler(0.0, 0.0, math.radians(yaw_deg))  # 使用 tf 中的 quaternion_from_euler
        pose_msg.pose.pose.orientation.x = quaternion[0]
        pose_msg.pose.pose.orientation.y = quaternion[1]
        pose_msg.pose.pose.orientation.z = quaternion[2]
        pose_msg.pose.pose.orientation.w = quaternion[3]
        self.pose_pub.publish(pose_msg)

    def new_update_pose(self, event=None):
        try:
            (trans, rot) = self.tf_listener.lookupTransform('/map', '/base_link', rospy.Time(0))
            euler = tf.transformations.euler_from_quaternion(rot)
            time_now = rospy.Time.now()

            if not hasattr(self, 'pose_initialized') or not self.pose_initialized:
                if hasattr(self, 'ekf'):
                    self.ekf.initialize(trans[0], trans[1], euler[2], time_now)
                self.pose_initialized = True
            else:
                if hasattr(self, 'ekf'):
                    # 预测和更新EKF
                    self.ekf.predict(time_now)
                    self.ekf.update_tf_pose(trans[0], trans[1], euler[2])

                    # 更新导航使用的姿态
                    state = self.ekf.get_state()
                    self.yaw = state[2]
                else:
                    self.yaw = euler[2]
        except:
            pass

    def new_fine_tune_pid(self, target_yaw, front_distance=None, left_distance=None,
                          right_distance=None, back_distance=None, task_type="navigation", timeout=60):
        """简化版PID微调函数，使用恒定速度而非动态缩放"""
        # 初始化变量（保持不变）
        time_count = 0
        stable_count = 0
        exception_count = 0
        update_timer = rospy.Timer(rospy.Duration(0.1), self.update_pose)
        result = False

        # 控制参数
        precision = 0.03  # 位置精度要求: 3cm
        yaw_precision = 3.0  # 角度精度要求: 3度
        required_stable_counts = 2  # 稳定计数要求
        max_linear_speed = 1.0  # 最大线速度
        max_angular_speed = 8.0  # 最大角速度
        # 移除最小速度比例参数，因为我们不再需要动态缩放
        # min_speed_ratio = 0.50  # 最小速度比例

        try:
            # 重置PID累积误差
            self.w_e_all = 0
            self.p_e_all = 0

            # 确保有滤波后的雷达数据属性
            if not hasattr(self, 'filtered_x_f'):
                self.filtered_x_f = self.x_f
                self.filtered_x_b = self.x_b
                self.filtered_y_l = self.y_l
                self.filtered_y_r = self.y_r

            rospy.loginfo("开始简化PID微调 -> [朝向: %d°, 前: %s, 左: %s, 右: %s, 后: %s]",
                          target_yaw, front_distance, left_distance, right_distance, back_distance)

            # 辅助函数：正规化角度误差（保持不变）
            def normalize_angle_error(target, current):
                current_deg = (current / 3.1415926 * 180 + 180) % 360
                error = target - current_deg
                if error > 180:
                    error -= 360
                elif error < -180:
                    error += 360
                return error

            # 控制循环
            rate = rospy.Rate(15)  # 15Hz控制率
            while not rospy.is_shutdown() and time_count < timeout * 15:
                try:
                    # 获取当前状态
                    current_theta = self.yaw

                    # 计算误差
                    yaw_error = normalize_angle_error(target_yaw, current_theta)
                    front_error = None if front_distance is None else front_distance - self.filtered_x_f
                    left_error = None if left_distance is None else left_distance - self.filtered_y_l
                    right_error = None if right_distance is None else right_distance - self.filtered_y_r
                    back_error = None if back_distance is None else back_distance - self.filtered_x_b

                    # 创建速度命令
                    speed = Twist()

                    # 角度控制 - 移除动态缩放，使用恒定值
                    p_pid = self.p_pid_cal(target_yaw, current_theta)
                    # 不再使用动态缩放，直接使用PID输出
                    speed.angular.z = p_pid / 180.0 * 3.14159265359  # 直接使用PID输出，不进行缩放

                    # 位置控制 - 移除动态缩放，使用恒定值
                    for error_type, distance, error, direction in [
                        ("front", front_distance, front_error, 1),
                        ("back", back_distance, back_error, -1),
                        ("left", left_distance, left_error, 1),
                        ("right", right_distance, right_error, -1)
                    ]:
                        if distance is not None and error is not None:
                            if error_type in ["front", "back"]:
                                attr_name = "filtered_x_f" if error_type == "front" else "filtered_x_b"
                                pid_val = self.w_pid_cal(distance, getattr(self, attr_name))
                                # 不再使用动态缩放，直接使用PID输出
                                speed.linear.x = pid_val * direction
                            else:  # left or right
                                attr_name = "filtered_y_l" if error_type == "left" else "filtered_y_r"
                                pid_val = self.w_pid_cal(distance, getattr(self, attr_name))
                                # 不再使用动态缩放，直接使用PID输出
                                speed.linear.y = pid_val * direction

                    # 限制最大速度（保持不变）
                    speed.linear.x = max(min(speed.linear.x, max_linear_speed), -max_linear_speed)
                    speed.linear.y = max(min(speed.linear.y, max_linear_speed), -max_linear_speed)
                    speed.angular.z = max(min(speed.angular.z, max_angular_speed), -max_angular_speed)

                    # 当多个方向同时控制时，降低整体速度
                    if speed.linear.x != 0 and speed.linear.y != 0:
                        speed.linear.x *= 0.7
                        speed.linear.y *= 0.7

                    # 发布速度命令
                    self.cmd_vel_pub.publish(speed)

                    # 检查是否达到目标（保持不变）
                    position_errors_ok = True
                    for error_type, error in [
                        ("yaw", abs(yaw_error)),
                        ("front", abs(front_error) if front_distance is not None else None),
                        ("back", abs(back_error) if back_distance is not None else None),
                        ("left", abs(left_error) if left_distance is not None else None),
                        ("right", abs(right_error) if right_distance is not None else None)
                    ]:
                        if error is not None:
                            threshold = yaw_precision if error_type == "yaw" else precision
                            if error > threshold:
                                position_errors_ok = False
                                break

                    # 更新稳定计数（保持不变）
                    if position_errors_ok:
                        stable_count += 1
                        if stable_count >= required_stable_counts:
                            # 停止机器人
                            self.cmd_vel_pub.publish(Twist())
                            rospy.loginfo("PID微调成功完成！用时: %.2f秒", time_count / 15.0)
                            result = True
                            break
                    else:
                        stable_count = 0

                    # 输出进度信息（保持不变）
                    if time_count % 15 == 0:  # 每秒输出一次
                        current_deg = (current_theta / 3.1415926 * 180 + 180) % 360
                        rospy.loginfo("PID微调进度 - 朝向:%.1f°(误差:%.1f°), 稳定计数:%d/%d",
                                      current_deg, abs(yaw_error), stable_count, required_stable_counts)

                except Exception as e:
                    exception_count += 1
                    if exception_count >= 3:  # 连续3次异常才终止
                        rospy.logerr("PID微调错误: %s", e)
                        self.cmd_vel_pub.publish(Twist())
                        break
                    else:
                        rospy.logwarn("PID微调遇到异常: %s，尝试恢复...", e)

                time_count += 1
                rate.sleep()

            if not result:
                # 超时处理
                rospy.logwarn("PID微调超时，停止调整")
                self.cmd_vel_pub.publish(Twist())

        finally:
            # 确保定时器关闭
            update_timer.shutdown()

        return result

    def navigate_to_goal_pid(self, coordinates, x_z=None, y_z=None, yaw=None, timeout=60, task_type="navigation"):
        """先导航到目标点，然后可选择性地进行基于雷达的PID微调

        Args:
            coordinates: 导航目标坐标 [x, y, yaw]
            x_z: 与墙壁的前后距离，正值为前方距离，负值为后方距离，None表示不调整
            y_z: 与墙壁的左右距离，正值为左侧距离，负值为右侧距离，None表示不调整
            yaw: 微调时的目标朝向角度，None表示使用coordinates中的朝向
            timeout: 微调超时时间（秒）
            task_type: 任务类型，"navigation"或"shooting"

        Returns:
            bool: 导航和微调是否都成功
        """
        # 先进行正常导航
        nav_result = self.navigate_to_goal(coordinates)
        # 如果导航成功且需要微调（至少有一个微调参数不为None）
        if nav_result and (x_z is not None or y_z is not None or yaw is not None):
            rospy.loginfo("导航成功，开始PID微调...")

            # 设置微调参数
            front_distance = None
            back_distance = None
            left_distance = None
            right_distance = None

            # 处理前后方向微调
            if x_z is not None:
                if x_z > 0:
                    front_distance = x_z
                else:
                    back_distance = -x_z  # 转为正值

            # 处理左右方向微调
            if y_z is not None:
                if y_z > 0:
                    left_distance = y_z
                else:
                    right_distance = -y_z  # 转为正值

            # 确定目标朝向
            target_yaw = yaw if yaw is not None else coordinates[2]

            # 执行PID微调，使用关键字参数确保正确传递
            tune_result = self.new_fine_tune_pid(target_yaw, front_distance, left_distance,
                                                 right_distance, back_distance, task_type=task_type, timeout=timeout)

            if tune_result:
                rospy.loginfo("导航和PID微调都成功完成")
            else:
                rospy.logwarn("导航成功但PID微调失败")

            return tune_result

        return nav_result

    def update_pose(self, event=None):
        try:
            (trans, rot) = self.tf_listener.lookupTransform('/map', '/base_link', rospy.Time(0))
            euler = tf.transformations.euler_from_quaternion(rot)
            self.yaw = euler[2]  # 获取Z轴旋转角
        except:
            pass

    def on_goal_done(self, status, result):
        rospy.loginfo("导航完成，状态: {}，结果: {}".format(status, result))

    def on_goal_activate(self):
        rospy.loginfo("导航目标已激活。")

    def on_goal_feedback(self, feedback):
        rospy.loginfo("接收到导航反馈: {}".format(feedback))

    def navigate_to_goal(self, coordinates):
        rospy.loginfo("正在导航到目标: {}".format(coordinates))
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = 'map'
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x = coordinates[0]
        goal.target_pose.pose.position.y = coordinates[1]
        quaternion = quaternion_from_euler(0.0, 0.0, math.radians(coordinates[2]))  # 使用 tf 中的 quaternion_from_euler
        goal.target_pose.pose.orientation.x = quaternion[0]
        goal.target_pose.pose.orientation.y = quaternion[1]
        goal.target_pose.pose.orientation.z = quaternion[2]
        goal.target_pose.pose.orientation.w = quaternion[3]

        self.move_client.send_goal(goal, self.on_goal_done, self.on_goal_activate, self.on_goal_feedback)
        achieved = self.move_client.wait_for_result(rospy.Duration(60))

        if not achieved:
            return False
        else:
            state = self.move_client.get_state()  # Get the state from the client
            return state == GoalStatus.SUCCEEDED  # Return the direct comparison result

    def cancel_all_goals(self):
        self.move_client.cancel_all_goals()
        rospy.loginfo("所有导航目标已取消。")
        return True


def drive_forward(linear_x=0.20, linear_y=0.20, angular_z=0.0, duration=2):
    cmd_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=10)
    rate = rospy.Rate(10)
    velocity = Twist()
    velocity.linear.x = linear_x
    velocity.linear.y = linear_y
    velocity.angular.z = angular_z
    start_time = time.time()

    while not rospy.is_shutdown() and (time.time() - start_time) < duration:
        cmd_pub.publish(velocity)
        rate.sleep()


def play_audio(file_path):
    if os.path.isfile(file_path):
        os.system("mplayer {}".format(file_path))
    else:
        rospy.logwarn("音频文件不存在: {}".format(file_path))






def calculate_result(val1, val2, operation):
    """根据两个识别值和运算符计算结果"""
    rospy.loginfo("开始计算: %d %s %d", val1, operation, val2)

    if operation == "add":
        result = val1 + val2
        rospy.loginfo("加法运算: %d + %d = %d", val1, val2, result)
    elif operation == "sub":
        result = val1 - val2
        rospy.loginfo("减法运算: %d - %d = %d", val1, val2, result)
    elif operation == "mul":
        result = val1 * val2
        rospy.loginfo("乘法运算: %d * %d = %d", val1, val2, result)
    elif operation == "div" and val2 != 0:
        result = val1 / float(val2)
        rospy.loginfo("除法运算: %d / %d = %.2f", val1, val2, result)
    else:
        rospy.logwarn("无效运算或除数为零，返回val1: %d", val1)
        result = val1

    rospy.loginfo("计算完成，结果: %s，将转为整数: %d", result, int(result))
    return result





def navigate_to_task_point(navigator, task_idx, goals):
    rospy.loginfo("正在导航到任务点 %d", task_idx)

    
    x_z = None
    y_z = None
    yaw = None

    # 根据不同任务点设置不同的微调参数
    if task_idx == 1:
        # 任务点1的特定微调
        x_z = 1.045  # 前方距离
        y_z = 0.555  # 左侧距离
        yaw = 90  # 朝向0度
    elif task_idx == 2:
        # 任务点2的特定微调
        x_z = 0.985
        y_z = 0.88
        yaw = 90
    elif task_idx == 3:
        # 任务点3的特定微调
        x_z = 0.985
        y_z = -0.53
        yaw = 90
    elif task_idx == 4:
        # 任务点4的特定微调
        x_z = 1.04
        y_z = 0.525
        yaw = 90
    # ... 任务点5-9的微调参数 ...
    elif task_idx == 5:
        x_z = 1.00
        y_z = 0.875
        yaw = 90
    else:
        rospy.logwarn("未知任务点索引: %d，使用默认导航", task_idx)

    # 执行导航并返回结果
    return navigator.navigate_to_goal_pid(goals[task_idx], x_z=x_z, y_z=y_z, yaw=yaw)



class BigModelRecognizer:
    def __init__(self):
        self.bridge = CvBridge()
        self.last_image = None
        rospy.Subscriber("/usb_cam/image_raw", Image, self.image_callback)

    def image_callback(self, msg):
        self.last_image = msg

    def recognize(self):
        # 等待有图像
        while self.last_image is None and not rospy.is_shutdown():
            rospy.sleep(0.1)
        # 强制保存最新图片
        image_path = '/home/abot/ws/src/robot_slam/image/captured_image.jpg'
        try:
            cv_image = self.bridge.imgmsg_to_cv2(self.last_image, "bgr8")
            import cv2
            cv2.imwrite(image_path, cv_image)
        except Exception as e:
            rospy.logwarn("保存图片失败: %s", e)
            return 0
        url = upload_image_to_oss()
        if url:
            result = chat_with_image(url)
            rospy.loginfo("大模型识别结果: %s", result)
            try:
                return int(result)
            except Exception as e:
                rospy.logwarn("识别结果无法转为数字: %s", e)
                return 0
        else:
            rospy.logwarn("图片上传失败")
            return 0
 
    def text_recognize(self):
        # 等待有图像
        while self.last_image is None and not rospy.is_shutdown():
            rospy.sleep(0.1)
        # 强制保存最新图片
        image_path = '/home/abot/ws/src/robot_slam/image/captured_image.jpg'
        try:
            cv_image = self.bridge.imgmsg_to_cv2(self.last_image, "bgr8")
            import cv2
            cv2.imwrite(image_path, cv_image)
        except Exception as e:
            rospy.logwarn("保存图片失败: %s", e)
            return ""
        url = upload_image_to_oss1()
        if url:
            result = chat_with_image1(url)
            rospy.loginfo("大模型文字识别结果: %s", result)
            if result is None:
                return ""
            return result
        else:
            rospy.logwarn("图片上传失败")
            return ""

if __name__ == "__main__":
    # 初始化ROS节点
    rospy.init_node('custom_robot_navigator', anonymous=True)
    # 新增：订阅AR和目标位置话题
    rospy.Subscriber('/ar_pose_marker', AlvarMarkers, ar_cb)
    rospy.Subscriber('/object_position', Point, find_cb)
    # 加载路径点坐标
    goals_x = rospy.get_param('~goalListX', '2.0,2.0,2.0').split(',')
    goals_y = rospy.get_param('~goalListY', '2.0,4.0,2.0').split(',')
    goals_yaw = rospy.get_param('~goalListYaw', '0,90.0,2.0').split(',')

    # 转换坐标为浮点数数组
    goals = []
    for x, y, yaw in zip(goals_x, goals_y, goals_yaw):
        goals.append([float(x.strip()), float(y.strip()), float(yaw.strip())])

    # 创建导航器实例
    navigator = Navigator()
    big_model = BigModelRecognizer()
    # 等待按回车启动
    rospy.loginfo("输入1开始...")
    while True:
        user_input=raw_input()
        if user_input.strip()=="1":
            break
        else:
            rospy.loginfo("输入1开始...")
    # 记录总任务开始时间
    total_start_time = rospy.Time.now()
    rospy.loginfo("===== 总任务计时开始 =====")
    text_1 = text_2 = text_3 = text_4 = ""
    # 第一面墙
    rospy.loginfo("===== 开始处理第一面墙 =====")
    area1_start_time = rospy.Time.now()
  
    navigator.navigate_to_goal_pid(goals[14])  # 导航到第一面墙第一个识别点

  
    rospy.loginfo("到达第一面墙第一个识别点，重置检测状态")
    reset_ids(navigator)
    rospy.sleep(2)
    detect_start_time = rospy.Time.now()
    valid_id = 0
    timeout=1.5
    while (rospy.Time.now() - detect_start_time).to_sec() < timeout:
    # 优先使用AR识别结果，若无则使用目标位置识别（可根据需求调整优先级）
        if 1<=id<=9 :
            valid_id = id
            rospy.loginfo("检测到AR(标记，ID: %d", valid_id)
            break
        elif 1<=find_id_3<=9:
            valid_id = find_id_3
            rospy.loginfo("检测到目标位置，ID: %d", valid_id)
            break
        else:
            bigmodel_start=rospy.Time.now()
            while (rospy.Time.now() - detect_start_time).to_sec() <1.0:
                bm_id=big_model.recognize()
                rospy.loginfo("检测到大模型识别结果，ID: %d", valid_id)
                if 1<=bm_id<=9:
                    valid_id=bm_id
                    break
            if valid_id !=0:
                break
        rospy.sleep(0.1)

        
    set_id = valid_id
    print(set_id)

    if set_id == 1:
        rospy.loginfo("识别结果为香蕉"   )
        message= "香蕉"
        navigator.voice_publisher(message)    
    elif set_id == 2:
        rospy.loginfo("识别结果为苹果"   )
        message= "苹果"
        navigator.voice_publisher(message)
    elif set_id == 3:
        rospy.loginfo("识别结果为梨"   )
        message= "梨"
        navigator.voice_publisher(message)
    elif set_id == 4:
        rospy.loginfo("识别结果为葡萄"   )
        message= "葡萄"
        navigator.voice_publisher(message)
    elif set_id == 5:
        rospy.loginfo("识别结果为汉字五"   )
        message= "汉字五"
        navigator.voice_publisher(message)
    elif set_id == 6:
        rospy.loginfo("识别结果为汉字六"   )
        message= "汉字六"
        navigator.voice_publisher(message)
    elif set_id == 7:
        rospy.loginfo("识别结果为二维码七"   )
        message= "二维码七"
        navigator.voice_publisher(message)
    elif set_id == 8:
        rospy.loginfo("识别结果为二维码八"   )
        message= "二维码八"
        navigator.voice_publisher(message)

    navigator.navigate_to_goal_pid(goals[15])#第一面墙 第二个识别点    

    rospy.loginfo("到达第一面墙第二个识别点，识别物体中...")
    reset_ids(navigator)
    rospy.sleep(2)
    detect_start_time = rospy.Time.now()
    valid_id = 0
    timeout=1.5
    while (rospy.Time.now() - detect_start_time).to_sec() < timeout:
        if 1<=id<=9 :
            valid_id = id
            rospy.loginfo("检测到AR(标记，ID: %d", valid_id)
            break
        elif 1<=find_id_3<=9:
            valid_id = find_id_3
            rospy.loginfo("检测到目标位置，ID: %d", valid_id)
            break
        else:
            bigmodel_start=rospy.Time.now()
            while (rospy.Time.now() - detect_start_time).to_sec() <1.0:
                bm_id=big_model.recognize()
                rospy.loginfo("检测到大模型识别结果，ID: %d", valid_id)
        if 1<=bm_id<=9:
            valid_id=bm_id
            break
            if valid_id !=0:
                break
        rospy.sleep(0.1)
    
    check_id = valid_id
    print(check_id)
    if check_id == set_id:
        bigmodel_start=rospy.Time.now()
        while (rospy.Time.now() - detect_start_time).to_sec() <1.0:
                text=big_model.text_recognize()
                rospy.loginfo("检测到大模型识别文字,文字:%s", text)
                if text != "":
                    rospy.loginfo("识别成功，转为识别第二面墙")
                    text_1=text
                    message= text_1
                    navigator.voice_publisher(message)
                    break
        rospy.sleep(0.1)
    else:
        navigator.navigate_to_goal_pid(goals[15])   #第一面墙 第三个识别点
        rospy.loginfo("到达第一面墙第三个识别点，识别物体中...")
        reset_ids(navigator)
        rospy.sleep(2)
        detect_start_time = rospy.Time.now()
        valid_id = 0
        timeout=1.5
        while (rospy.Time.now() - detect_start_time).to_sec() < timeout:
            if 1<=id<=9 :
                valid_id = id
                rospy.loginfo("检测到AR(标记，ID: %d", valid_id)
                break
            elif 1<=find_id_3<=9:
                valid_id = find_id_3
                rospy.loginfo("检测到目标位置，ID: %d", valid_id)
                break
            else:
                bigmodel_start=rospy.Time.now()
                while (rospy.Time.now() - detect_start_time).to_sec() <1.0:
                    bm_id=big_model.recognize()
                    rospy.loginfo("检测到大模型识别结果，ID: %d", valid_id)
                if 1<=bm_id<=9:
                    valid_id=bm_id
                    break
                if valid_id !=0:
                    break
            rospy.sleep(0.1)
        check_id = valid_id
        print(check_id)
        if check_id == set_id:
            bigmodel_start=rospy.Time.now()
            while (rospy.Time.now() - detect_start_time).to_sec() <1.0:
                text=big_model.text_recognize()
                rospy.loginfo("检测到大模型识别文字,文字:%s", text)
                if text != "":
                    rospy.loginfo("识别成功，转为识别第二面墙")
                    text_1=text
                    message= text_1
                    navigator.voice_publisher(message)
                    break
        rospy.sleep(0.1)    

    rospy.loginfo("===== 开始处理第二面墙 =====")
    navigator.navigate_to_goal_pid(goals[16])#第二面墙 第一个识别点    

    rospy.loginfo("到达第二面墙第一个识别点，识别物体中...")
    reset_ids(navigator)
    rospy.sleep(2)
    detect_start_time = rospy.Time.now()
    valid_id = 0
    timeout=1.5
    while (rospy.Time.now() - detect_start_time).to_sec() < timeout:
        if 1<=id<=9 :
            valid_id = id
            rospy.loginfo("检测到AR(标记，ID: %d", valid_id)
            break
        elif 1<=find_id_3<=9:
            valid_id = find_id_3
            rospy.loginfo("检测到目标位置，ID: %d", valid_id)
            break
        else:
            bigmodel_start=rospy.Time.now()
            while (rospy.Time.now() - detect_start_time).to_sec() <1.0:
                bm_id=big_model.recognize()
                rospy.loginfo("检测到大模型识别结果，ID: %d", valid_id)
        if 1<=bm_id<=9:
            valid_id=bm_id
            break
            if valid_id !=0:
                break
        rospy.sleep(0.1)
        check_id = valid_id
        if check_id == set_id:
            bigmodel_start=rospy.Time.now()
            while (rospy.Time.now() - detect_start_time).to_sec() <1.0:
                text=big_model.text_recognize()
                rospy.loginfo("检测到大模型识别文字,文字:%s", text)
                if text != "":
                    rospy.loginfo("识别成功，转为识别第三面墙")
                    text_2=text
                    message= text_2
                    navigator.voice_publisher(message)
                    break
            rospy.sleep(0.1)    
        else:
            navigator.navigate_to_goal_pid(goals[17])#第二面墙 第二个识别点
            rospy.loginfo("到达第二面墙第二个识别点，识别物体中...")
            reset_ids(navigator)
            rospy.sleep(2)
            detect_start_time = rospy.Time.now()
            valid_id = 0
            timeout=1.5
            while (rospy.Time.now() - detect_start_time).to_sec() < timeout:
                if 1<=id<=9 :
                    valid_id = id
                    rospy.loginfo("检测到AR(标记，ID: %d", valid_id)
                    break
                elif 1<=find_id_3<=9:
                    valid_id = find_id_3
                    rospy.loginfo("检测到目标位置，ID: %d", valid_id)
                    break
                else:
                    bigmodel_start=rospy.Time.now()
                    while (rospy.Time.now() - detect_start_time).to_sec() <1.0:
                        bm_id=big_model.recognize()
                    rospy.loginfo("检测到大模型识别结果，ID: %d", valid_id)
                    if 1<=bm_id<=9:
                        valid_id=bm_id
                        break
                    if valid_id !=0:
                        break
            rospy.sleep(0.1)
            check_id = valid_id
            if check_id  == set_id:
                bigmodel_start=rospy.Time.now()
                while (rospy.Time.now() - detect_start_time).to_sec() <1.0:
                    text=big_model.text_recognize()
                    rospy.loginfo("检测到大模型识别文字,文字:%s", text)
                    if text != "":
                        rospy.loginfo("识别成功，转为识别第三面墙")
                        text_2=text
                        message= text_2
                        navigator.voice_publisher(message)
                        break
                rospy.sleep(0.1)    
            else:
                navigator.navigate_to_goal_pid(goals[18])#第二面墙 第三个识别点
                rospy.loginfo("到达第二面墙第三个识别点，识别物体中...")
                reset_ids(navigator)
                rospy.sleep(2)
                detect_start_time = rospy.Time.now()
                valid_id = 0
                timeout=1.5
                while (rospy.Time.now() - detect_start_time).to_sec() < timeout:
                    if 1<=id<=9 :
                        valid_id = id
                        rospy.loginfo("检测到AR(标记，ID: %d", valid_id)
                        break
                    elif 1<=find_id_3<=9:
                        valid_id = find_id_3
                        rospy.loginfo("检测到目标位置，ID: %d", valid_id)
                        break
                    else:
                        bigmodel_start=rospy.Time.now()
                        while (rospy.Time.now() - detect_start_time).to_sec() <1.0:
                            bm_id=big_model.recognize()
                            rospy.loginfo("检测到大模型识别结果，ID: %d", valid_id)
                            if 1<=bm_id<=9:
                                valid_id=bm_id
                                break
                        if valid_id !=0:
                            break
                rospy.sleep(0.1)
                check_id = valid_id
                if check_id == set_id:
                    bigmodel_start=rospy.Time.now()
                    while (rospy.Time.now() - detect_start_time).to_sec() <1.0:
                        text=big_model.text_recognize()
                        rospy.loginfo("检测到大模型识别文字,文字:%s", text)
                        if text != "":
                            rospy.loginfo("识别成功，转为识别第三面墙")
                            text_2=text
                            message= text_2
                            navigator.voice_publisher(message)
                            break
                    rospy.sleep(0.1)    

    rospy.loginfo("===== 开始处理第三面墙 =====")
    navigator.navigate_to_goal_pid(goals[19])#第三面墙 第一个识别点    

    rospy.loginfo("到达第三面墙第一个识别点，识别物体中...")
    reset_ids(navigator)
    rospy.sleep(2)
    detect_start_time = rospy.Time.now()
    valid_id = 0
    timeout=1.5
    while (rospy.Time.now() - detect_start_time).to_sec() < timeout:
        if 1<=id<=9 :
            valid_id = id
            rospy.loginfo("检测到AR(标记，ID: %d", valid_id)
            break
        elif 1<=find_id_3<=9:
            valid_id = find_id_3
            rospy.loginfo("检测到目标位置，ID: %d", valid_id)
            break
        else:
            bigmodel_start=rospy.Time.now()
            while (rospy.Time.now() - detect_start_time).to_sec() <1.0:
                bm_id=big_model.recognize()
                rospy.loginfo("检测到大模型识别结果，ID: %d", valid_id)
                if 1<=bm_id<=9:
                    valid_id=bm_id
                    break
            if valid_id !=0:
                break
        rospy.sleep(0.1)
        check_id = valid_id
        if check_id == set_id:
            bigmodel_start=rospy.Time.now()
            while (rospy.Time.now() - detect_start_time).to_sec() <1.0:
                text=big_model.text_recognize()
                rospy.loginfo("检测到大模型识别文字,文字:%s", text)
                if text != "":
                    rospy.loginfo("识别成功，转为识别第四面墙")
                    text_3=text
                    message= text_3
                    navigator.voice_publisher(message)
                    break
            rospy.sleep(0.1)    
        else:
            navigator.navigate_to_goal_pid(goals[20])#第三面墙 第二个识别点
            rospy.loginfo("到达第三面墙第二个识别点，识别物体中...")
            reset_ids(navigator)
            rospy.sleep(2)
            detect_start_time = rospy.Time.now()
            valid_id = 0
            timeout=1.5
            while (rospy.Time.now() - detect_start_time).to_sec() < timeout:
                if 1<=id<=9 :
                    valid_id = id
                    rospy.loginfo("检测到AR(标记，ID: %d", valid_id)
                    break
                elif 1<=find_id_3<=9:
                    valid_id = find_id_3
                    rospy.loginfo("检测到目标位置，ID: %d", valid_id)
                    break
                else:
                    bigmodel_start=rospy.Time.now()
                    while (rospy.Time.now() - detect_start_time).to_sec() <1.0:
                        bm_id=big_model.recognize()
                        rospy.loginfo("检测到大模型识别结果，ID: %d", valid_id)
                        if 1<=bm_id<=9:
                            valid_id=bm_id
                            break
                    if valid_id !=0:
                        break
            rospy.sleep(0.1)
            check_id = valid_id
            if check_id  == set_id:
                bigmodel_start=rospy.Time.now()
                while (rospy.Time.now() - detect_start_time).to_sec() <1.0:
                    text=big_model.text_recognize()
                    rospy.loginfo("检测到大模型识别文字,文字:%s", text)
                    if text != "":
                        rospy.loginfo("识别成功，转为识别第四面墙")
                        text_3=text
                        message= text_3
                        navigator.voice_publisher(message)
                        break
                rospy.sleep(0.1)    
            else:
                navigator.navigate_to_goal_pid(goals[21])#第三面墙 第三个识别点
                rospy.loginfo("到达第二面墙第三个识别点，识别物体中...")
                reset_ids(navigator)
                rospy.sleep(2)
                detect_start_time = rospy.Time.now()
                valid_id = 0
                timeout=1.5
                while (rospy.Time.now() - detect_start_time).to_sec() < timeout:
                    if 1<=id<=9 :
                        valid_id = id
                        rospy.loginfo("检测到AR(标记，ID: %d", valid_id)
                        break
                    elif 1<=find_id_3<=9:
                        valid_id = find_id_3
                        rospy.loginfo("检测到目标位置，ID: %d", valid_id)
                        break
                    else:
                        bigmodel_start=rospy.Time.now()
                        while (rospy.Time.now() - detect_start_time).to_sec() <1.0:
                            bm_id=big_model.recognize()
                            rospy.loginfo("检测到大模型识别结果，ID: %d", valid_id)
                            if 1<=bm_id<=9:
                                valid_id=bm_id
                                break
                        if valid_id !=0:
                            break
                rospy.sleep(0.1)
                check_id = valid_id
                if check_id == set_id:
                    bigmodel_start=rospy.Time.now()
                    while (rospy.Time.now() - detect_start_time).to_sec() <1.0:
                        text=big_model.text_recognize()
                        rospy.loginfo("检测到大模型识别文字,文字:%s", text)
                        if text != "":
                            rospy.loginfo("识别成功，转为识别第四面墙")
                            text_3=text
                            message= text_3
                            navigator.voice_publisher(message)
                            break
                    rospy.sleep(0.1)

    rospy.loginfo("===== 开始处理第四面墙 =====")
    navigator.navigate_to_goal_pid(goals[22])#第四面墙 第一个识别点    

    rospy.loginfo("到达第四面墙第一个识别点，识别物体中...")
    reset_ids(navigator)
    rospy.sleep(2)
    detect_start_time = rospy.Time.now()
    valid_id = 0
    timeout=1.5
    while (rospy.Time.now() - detect_start_time).to_sec() < timeout:
        if 1<=id<=9 :
            valid_id = id
            rospy.loginfo("检测到AR(标记，ID: %d", valid_id)
            break
        elif 1<=find_id_3<=9:
            valid_id = find_id_3
            rospy.loginfo("检测到目标位置，ID: %d", valid_id)
            break
        else:
            bigmodel_start=rospy.Time.now()
            while (rospy.Time.now() - detect_start_time).to_sec() <1.0:
                bm_id=big_model.recognize()
                rospy.loginfo("检测到大模型识别结果，ID: %d", valid_id)
                if 1<=bm_id<=9:
                    valid_id=bm_id
                    break
            if valid_id !=0:
                break
        rospy.sleep(0.1)
        check_id = valid_id
        if check_id == set_id:
            bigmodel_start=rospy.Time.now()
            while (rospy.Time.now() - detect_start_time).to_sec() <1.0:
                text=big_model.text_recognize()
                rospy.loginfo("检测到大模型识别文字,文字:%s", text)
                if text != "":
                    rospy.loginfo("识别成功")
                    text_4=text
                    message= text_4
                    navigator.voice_publisher(message)
                    break
            rospy.sleep(0.1)    
        else:
            navigator.navigate_to_goal_pid(goals[20])#第四面墙 第二个识别点
            rospy.loginfo("到达第四面墙第二个识别点，识别物体中...")
            reset_ids(navigator)
            rospy.sleep(2)
            detect_start_time = rospy.Time.now()
            valid_id = 0
            timeout=1.5
            while (rospy.Time.now() - detect_start_time).to_sec() < timeout:
                if 1<=id<=9 :
                    valid_id = id
                    rospy.loginfo("检测到AR(标记，ID: %d", valid_id)
                    break
                elif 1<=find_id_3<=9:
                    valid_id = find_id_3
                    rospy.loginfo("检测到目标位置，ID: %d", valid_id)
                    break
                else:
                    bigmodel_start=rospy.Time.now()
                    while (rospy.Time.now() - detect_start_time).to_sec() <1.0:
                        bm_id=big_model.recognize()
                        rospy.loginfo("检测到大模型识别结果，ID: %d", valid_id)
                        if 1<=bm_id<=9:
                            valid_id=bm_id
                            break
                    if valid_id !=0:
                        break
            rospy.sleep(0.1)
            check_id = valid_id
            if check_id  == set_id:
                bigmodel_start=rospy.Time.now()
                while (rospy.Time.now() - detect_start_time).to_sec() <1.0:
                    text=big_model.text_recognize()
                    rospy.loginfo("检测到大模型识别文字,文字:%s", text)
                    if text != "":
                        rospy.loginfo("识别成功")
                        text_4=text
                        message= text_4
                        navigator.voice_publisher(message)
                        break
                rospy.sleep(0.1)    
            else:
                navigator.navigate_to_goal_pid(goals[21])#第四面墙 第三个识别点
                rospy.loginfo("到达第四面墙第三个识别点，识别物体中...")
                reset_ids(navigator)
                rospy.sleep(2)
                detect_start_time = rospy.Time.now()
                valid_id = 0
                timeout=1.5
                while (rospy.Time.now() - detect_start_time).to_sec() < timeout:
                    if 1<=id<=9 :
                        valid_id = id
                        rospy.loginfo("检测到AR(标记，ID: %d", valid_id)
                        break
                    elif 1<=find_id_3<=9:
                        valid_id = find_id_3
                        rospy.loginfo("检测到目标位置，ID: %d", valid_id)
                        break
                    else:
                        bigmodel_start=rospy.Time.now()
                        while (rospy.Time.now() - detect_start_time).to_sec() <1.0:
                            bm_id=big_model.recognize()
                            rospy.loginfo("检测到大模型识别结果，ID: %d", valid_id)
                            if 1<=bm_id<=9:
                                valid_id=bm_id
                                break
                        if valid_id !=0:
                            break
                rospy.sleep(0.1)
                check_id = valid_id
                if check_id == set_id:
                    bigmodel_start=rospy.Time.now()
                    while (rospy.Time.now() - detect_start_time).to_sec() <1.0:
                        text=big_model.text_recognize()
                        rospy.loginfo("检测到大模型识别文字,文字:%s", text)
                        if text != "":
                            rospy.loginfo("识别成功")
                            text_4=text
                            message= text_4
                            navigator.voice_publisher(message)
                            break
                    rospy.sleep(0.1)        

    # 四段文字收集后，汇总请求数字
    try:
        final_number = riddle_to_number(
            locals().get('text_1', ''),
            locals().get('text_2', ''),
            locals().get('text_3', ''),
            locals().get('text_4', '')
        )
        if final_number:
            rospy.loginfo("四段文字合成谜底数字: %s", final_number)
            final_id = int(final_number)
            message = "谜底结果为数字%d"%(final_id)
    except Exception as e:
        rospy.logwarn("合成谜底失败: %s", e)

    task_idx = int(final_id)
    navigate_to_task_point(navigator, task_idx, goals)
    rospy.sleep(1)
    message= "已导航到 %d 点"%(task_idx)
    navigator.voice_publisher(message)

    # 导航到终点
    rospy.loginfo("===== 开始导航至终点 =====")
    final_goal = 5
    final_start_time = rospy.Time.now()
    navigate_to_task_point(navigator, final_goal, goals)
    final_duration = (rospy.Time.now() - final_start_time).to_sec()
    rospy.loginfo("===== 终点导航完成 [用时: %.2f秒] =====", final_duration)

    # 计算总任务时间
    total_duration = (rospy.Time.now() - total_start_time).to_sec()
    rospy.loginfo("===== 总任务完成 [总用时: %.2f秒] =====", total_duration)

    # 播放结束音频
    message = "已导航到终点，比赛结束"
    navigator.voice_publisher(message)

    # 保持节点运行
    rospy.spin()

            


