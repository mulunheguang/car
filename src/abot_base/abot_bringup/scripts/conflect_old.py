#!/usr/bin/env python2
# -*- coding: utf-8 -*-

import rospy
import math
import actionlib
import serial
import time
import tf
from std_msgs.msg import String
from actionlib_msgs.msg import *
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist, Point
from tf_conversions import transformations
from math import pi, sin, cos
from ar_track_alvar_msgs.msg import AlvarMarkers, AlvarMarker
from sensor_msgs.msg import LaserScan
import sys
reload(sys)
sys.setdefaultencoding('utf-8')
import os
import threading

# 全局变量
serialPort = "/dev/shoot"
baudRate = 9600
ser = serial.Serial(port=serialPort, baudrate=baudRate, parity="N", bytesize=8, stopbits=1)

music_path="~/'07.mp3'"
Yaw_th = 0.0018

# 射击全局变量和阈值
Min_y = -0.49
Max_y = -0.43

# =================== 简化版时间记录系统 ===================
class SimpleTimeRecorder:
    """简化的时间记录器 - 只记录基本时间"""

    def __init__(self):
        self.start_time = None
        self.phase_start_time = None

    def start_competition(self):
        """开始比赛计时"""
        self.start_time = time.time()
        rospy.loginfo("⏰ 比赛开始计时: {}".format(time.strftime("%H:%M:%S", time.localtime(self.start_time))))

    def record_event(self, event_name, description=""):
        """记录事件时间点"""
        if self.start_time:
            current_time = time.time()
            elapsed = current_time - self.start_time
            rospy.loginfo("⏱️ [{}] {} - 用时: {:.2f}秒".format(
                time.strftime("%H:%M:%S", time.localtime(current_time)),
                description or event_name,
                elapsed
            ))

    def start_phase(self, phase_name, description=""):
        """开始一个阶段的计时"""
        self.phase_start_time = time.time()
        rospy.loginfo("🔄 开始{}".format(description))

    def end_phase(self, phase_name, description=""):
        """结束一个阶段的计时"""
        if self.phase_start_time:
            phase_duration = time.time() - self.phase_start_time
            rospy.loginfo("⏱️ {} 阶段用时: {:.2f}秒".format(description, phase_duration))
            return phase_duration
        return 0

# =================== 连续移动控制系统 ===================
class ContinuousMoveController:
    """连续移动控制器 - 仿照shoot.py的连续移动逻辑"""

    def __init__(self, navigation_demo):
        self.navi = navigation_demo

    def continuous_move_to_area(self, target_area, area_name, switch_distance=0.5):
        """连续移动到目标区域"""
        rospy.loginfo("🚀 开始快速移动到{}区域，目标: {}".format(area_name, target_area))

        self.send_area_goal(target_area)
        self.monitor_approach_distance(target_area, switch_distance)
        self.cancel_move_base()
        rospy.loginfo("✅ 到达{}区域附近，准备精确控制".format(area_name))

    def move_through_waypoints(self, waypoints, final_area_name):
        """连续经过路径点 - 核心效率提升功能"""
        rospy.loginfo("🔄 开始连续移动，经过{}个路径点到达{}".format(len(waypoints), final_area_name))

        for i, waypoint in enumerate(waypoints):
            if i == len(waypoints) - 1:
                # 最后一个点：接近时切换控制
                rospy.loginfo("🎯 到达最终区域点: {}".format(waypoint))
                self.continuous_move_to_area(waypoint, final_area_name)
            else:
                # 中间点：快速通过，不停止
                rospy.loginfo("⚡ 快速通过路径点{}: {}".format(i + 1, waypoint))
                self.send_area_goal(waypoint)
                self.monitor_pass_through(waypoint, pass_distance=0.15)

    def send_area_goal(self, target_area):
        """发送move_base目标"""
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = 'map'
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x = target_area[0]
        goal.target_pose.pose.position.y = target_area[1]
        goal.target_pose.pose.position.z = 0.0

        quat = transformations.quaternion_from_euler(0, 0, math.radians(target_area[2]))
        goal.target_pose.pose.orientation.x = quat[0]
        goal.target_pose.pose.orientation.y = quat[1]
        goal.target_pose.pose.orientation.z = quat[2]
        goal.target_pose.pose.orientation.w = quat[3]

        self.navi.move_base.send_goal(goal)
        rospy.loginfo("📡 发送move_base目标: {}".format(target_area))

    def cancel_move_base(self):
        """取消move_base，切换到精确控制"""
        self.navi.move_base.cancel_goal()
        rospy.loginfo("⏹️ 取消move_base，切换到精确控制")
        rospy.sleep(0.2)

    def monitor_approach_distance(self, target, switch_distance=0.5):
        """监控接近距离"""
        rate = rospy.Rate(10)
        while not rospy.is_shutdown():
            # 使用持续更新的坐标
            distance = math.sqrt(
                (self.navi.current_x - target[0]) ** 2 +
                (self.navi.current_y - target[1]) ** 2
            )

            rospy.loginfo("📏 距离目标: {:.3f}m，切换阈值: {:.3f}m".format(distance, switch_distance))

            if distance < switch_distance:
                rospy.loginfo("✅ 接近目标，距离{:.2f}m，切换控制模式".format(distance))
                break

            rate.sleep()

    def monitor_pass_through(self, waypoint, pass_distance=0.15):
        """监控通过路径点 - 接近即算通过，不停止"""
        rate = rospy.Rate(10)
        while not rospy.is_shutdown():
            distance = math.sqrt(
                (self.navi.current_x - waypoint[0]) ** 2 +
                (self.navi.current_y - waypoint[1]) ** 2
            )

            rospy.loginfo("📏 距离路径点: {:.3f}m，通过阈值: {:.3f}m".format(distance, pass_distance))

            if distance < pass_distance:
                rospy.loginfo("✅ 已通过路径点 {}，继续下一个".format(waypoint))
                break

            rate.sleep()

# =================== 射击控制系统 ===================
class ShootingController:
    """射击控制器 - 分离射击逻辑"""

    def __init__(self, navigation_demo):
        self.navi = navigation_demo
        self.current_target_id = None
        self.shooting_active = False
        self.shooting_completed = False
        
        # PID控制器
        self.angle_controller = PIController(kp=1.1, ki=0.35, min_output=-0.5, max_output=0.5)
        self.angle_controller2 = PIController(kp=1.5, ki=0.8, min_output=-0.5, max_output=0.5)
        self.last_time = rospy.get_time()
        
        # 环形靶相关属性
        self.ring_stable_count = 0
        self.ring_start_time = None
        self.ring_aligned = False
        
        # 移动靶相关属性
        self.position_history = []
        self.velocity_estimate = 0.0
        self.has_fired_first_shot_moving = False
        self.last_shot_time = 0
        
        # 当前射击目标类型
        self.current_target_type = None

    def start_shooting_sequence(self, target_id, target_type=None):
        """开始射击序列"""
        
        self.current_target_id = target_id
        self.current_target_type = target_type
        self.shooting_active = True
        self.shooting_completed = False
        
        # 设置射击标志
        rospy.loginfo("🔍 [状态设置检查] 开始设置射击标志...")
        self.navi.shoot_flog = True
        self.navi.flog = 0
        rospy.loginfo("🔍 [状态设置检查] 射击标志设置完成: shoot_flog={}, flog={}".format(self.navi.shoot_flog, self.navi.flog))
        
        rospy.loginfo("🔍 [射击启动] 启动后状态: shoot_flog={}, flog={}".format(self.navi.shoot_flog, self.navi.flog))
        rospy.loginfo("🔍 [射击启动] 启动后控制器状态: shooting_active={}, target_type={}".format(
            self.shooting_active, self.current_target_type))
        rospy.loginfo("🎯 开始射击序列，目标ID: {}, 类型: {}".format(target_id, target_type))

    def handle_ar_marker_shooting(self, marker):
        """处理AR标记射击逻辑 - 从原ar_cb中分离"""
        if not self.shooting_active or marker.id != self.current_target_id:
            return

        raw_ar_x = marker.pose.pose.position.x
        compensated_ar_x = raw_ar_x - self.navi.ar_offset_x
        
        ar_x_abs = abs(compensated_ar_x)
        current_time = rospy.get_time()
        dt = current_time - self.last_time
        self.last_time = current_time
        
        if ar_x_abs >= Yaw_th:
            # 使用不同的PID控制器
            if marker.id == 7:  # 最后一个目标使用不同的控制器
                angular_z = self.angle_controller2.update(compensated_ar_x, dt)
            else:
                angular_z = self.angle_controller.update(compensated_ar_x, dt)
                
            rospy.loginfo("AR原始偏移: %.4f, 补偿后偏移: %.4f, 角速度: %.4f" % (raw_ar_x, compensated_ar_x, angular_z))
            msg = Twist()
            msg.angular.z = -angular_z  
            self.navi.pub.publish(msg)
            
        elif ar_x_abs < Yaw_th:
            # 射击
            self.fire_shot()
            self.shooting_completed = True
            self.shooting_active = False
            rospy.loginfo("✅ 目标{}射击完成".format(marker.id))

    def fire_shot(self):
        """发射子弹"""
        try:
            if ser:
                ser.write(b'\x55\x01\x12\x00\x00\x00\x01\x69')
                rospy.loginfo("射击启动 (偏移补偿: %.2f)" % self.navi.ar_offset_x)
                rospy.sleep(0.1)
                ser.write(b'\x55\x01\x11\x00\x00\x00\x01\x68')
                rospy.loginfo("射击停止")
        except Exception as e:
            rospy.logerr("❌ 射击失败: %s", e)

    def stop_shooting_sequence(self):
        """停止射击序列"""
        self.shooting_active = False
        self.current_target_id = None
        rospy.loginfo("🛑 射击序列结束")

    def is_shooting_completed(self):
        """检查射击是否完成"""
        return self.shooting_completed

    # =================== 靶心检测函数 ===================
    def detect_ring_target_center(self, point_msg):
        """独立的环形靶靶心检测函数"""
        strategy = {
            'tolerance': 0.80
        }
        
        flog0 = point_msg.x - 320
        error = abs(flog0)
        
        # 靶心检测条件
        center_detected = error <= strategy['tolerance'] and point_msg.z == 255
        
        rospy.loginfo("🎯 [靶心检测] 位置: x={}, 误差={:.3f}, z={}, 检测到靶心: {}".format(
            point_msg.x, error, point_msg.z, center_detected))
        
        return center_detected, error, flog0

    # =================== 环形标靶策略 ===================
    def handle_ring_target_shooting(self, point_msg):
        """环形标靶 - 简化射击逻辑（PID微调完成后直接射击）"""
        rospy.loginfo("🔍 [环形靶射击] 收到数据: x={:.3f}, y={:.3f}, z={:.3f}".format(point_msg.x, point_msg.y, point_msg.z))
        rospy.loginfo("🔍 [环形靶射击] 当前状态: shoot_flog={}, flog={}, target_type={}".format(
            self.navi.shoot_flog, self.navi.flog, self.current_target_type))
        
        if not self.navi.shoot_flog or self.navi.flog != 0:
            rospy.loginfo("⚠️ [环形靶射击] 射击条件不满足: shoot_flog={}, flog={}".format(self.navi.shoot_flog, self.navi.flog))
            return

        if self.current_target_type != 'ring_target':
            rospy.loginfo("⚠️ [环形靶射击] 目标类型不匹配: 期望=ring_target, 实际={}".format(self.current_target_type))
            return

        # 调用靶心检测函数（保持代码结构，用于日志输出）
        center_detected, error, flog0 = self.detect_ring_target_center(point_msg)
        
        # 注释掉靶心检测条件，直接射击（因为PID微调已经确保停稳）
        # if center_detected:  # 注释掉靶心检测条件
        
        # PID微调完成后直接射击
        rospy.loginfo("🔫 [环形靶射击] PID微调完成，直接射击")
        self.navi.fire_shot()  # 第1发
        self.navi.fire_shot()  # 第2发（立即射击，无间隔）
        self.navi.flog = 4
        rospy.loginfo("✅ [环形靶射击] 射击完成，设置flog=4")

    # =================== 🖼️ 新增：图片检测功能 ===================
    def detect_image_target(self, image_filename, timeout=5.0):
        """检测指定图片文件中的物体"""
        # 从文件名提取ID
        import os
        filename = os.path.basename(image_filename)
        name_without_ext = os.path.splitext(filename)[0]
        
        try:
            image_id = int(name_without_ext)
            rospy.loginfo("🔍 [图片检测] 开始检测图片: {} (ID: {})".format(image_filename, image_id))
            
            # 等待检测结果
            start_time = time.time()
            while time.time() - start_time < timeout:
                try:
                    # 获取最新的检测结果
                    point_msg = rospy.wait_for_message('/object_position', Point, timeout=0.5)
                    
                    if point_msg.z == image_id:
                        rospy.loginfo("✅ [图片检测] 检测到目标图片: {} (ID: {})".format(image_filename, image_id))
                        return True, point_msg
                    elif point_msg.z != 255:
                        rospy.loginfo("⚠️ [图片检测] 检测到其他目标: ID={}".format(point_msg.z))
                        
                except rospy.ROSException:
                    continue
            
            rospy.logwarn("❌ [图片检测] 超时未检测到图片: {}".format(image_filename))
            return False, None
            
        except ValueError:
            rospy.logerror("❌ [图片检测] 文件名格式错误: {} (应该是数字.png)".format(image_filename))
            return False, None

    def detect_single_target_new(self, timeout=5.0):
        """🆕 重写：单靶检测逻辑 - 检测112.jpg"""
        rospy.loginfo("🔍 [单靶检测-图片] 开始检测单靶图片: 112.jpg")
        
        success, point_msg = self.detect_image_target("112.jpg", timeout)
        
        if success:
            rospy.loginfo("✅ [单靶检测-图片] 检测到112.jpg，位置: ({:.3f}, {:.3f})".format(point_msg.x, point_msg.y))
            return True
        else:
            rospy.logwarn("❌ [单靶检测-图片] 未检测到112.jpg")
            return False

    def detect_triple_target_new(self, timeout=5.0):
        """🆕 重写：三靶检测逻辑 - 检测111.jpg"""
        rospy.loginfo("🔍 [三靶检测-图片] 开始检测三靶图片: 111.jpg")
        
        success, point_msg = self.detect_image_target("111.jpg", timeout)
        
        if success:
            rospy.loginfo("✅ [三靶检测-图片] 检测到111.jpg，位置: ({:.3f}, {:.3f})".format(point_msg.x, point_msg.y))
            return True
        else:
            rospy.logwarn("❌ [三靶检测-图片] 未检测到111.jpg")
            return False

    def handle_image_target_shooting(self, point_msg):
        """🆕 图片目标射击逻辑"""
        rospy.loginfo("🔍 [图片目标射击] 收到数据: x={:.3f}, y={:.3f}, z={:.3f}".format(point_msg.x, point_msg.y, point_msg.z))
        
        if not self.navi.shoot_flog or self.navi.flog != 0:
            rospy.loginfo("⚠️ [图片目标射击] 射击条件不满足: shoot_flog={}, flog={}".format(self.navi.shoot_flog, self.navi.flog))
            return

        # 检查是否检测到目标
        if point_msg.z == 255:  # 255表示未检测到目标
            rospy.logwarn("⚠️ [图片目标射击] 未检测到目标")
            return

        # 检测到目标，执行射击
        rospy.loginfo("🎯 [图片目标射击] 检测到目标ID: {}, 位置: ({:.3f}, {:.3f})".format(point_msg.z, point_msg.x, point_msg.y))
        
        # 执行射击
        rospy.loginfo("🔫 [图片目标射击] 开始射击")
        self.navi.fire_shot()  # 第1发
        self.navi.fire_shot()  # 第2发（立即射击，无间隔）
        
        # 设置完成状态
        self.navi.flog = 4
        self.shooting_completed = True
        self.shooting_active = False
        rospy.loginfo("✅ [图片目标射击] 射击完成，设置flog=4")

    def check_target_exists(self, target_id):
        """检测指定ID的目标是否还存在 - 增强版"""
        try:
            # 获取最新的AR标记数据，设置较短超时
            markers = rospy.wait_for_message('/ar_pose_marker', AlvarMarkers, timeout=0.3)
            
            # 检查是否包含目标ID
            for marker in markers.markers:
                if marker.id == target_id:
                    rospy.loginfo("🔍 检测到目标{}号仍存在".format(target_id))
                    return True
            
            rospy.loginfo("✅ 目标{}号已消失，可能已被击倒".format(target_id))
            return False
            
        except rospy.ROSException:
            rospy.logwarn("⚠️ 无法获取AR标记数据，进行保守判断")
            # 保守策略：如果无法检测，假设目标仍存在，避免误判
            return True

    def detect_single_target(self, timeout=5.0):
        """检测单靶存在性（1个AR码）"""
        single_count = 0
        detection_frames = 0
        required_frames = 5  # 连续5帧确认
        confirmation_rate = 0.8  # 80%确认率
        
        rospy.loginfo("🔍 [单靶检测] 开始检测单靶区域...")
        start_time = time.time()
        
        while time.time() - start_time < timeout:
            try:
                markers = rospy.wait_for_message('/ar_pose_marker', AlvarMarkers, timeout=0.5)
                marker_count = len(markers.markers)
                
                if marker_count == 1:
                    single_count += 1
                    rospy.loginfo("🎯 [单靶检测] 检测到1个AR码")
                else:
                    rospy.loginfo("⚠️ [单靶检测] 检测到{}个AR码，期望1个".format(marker_count))
                
                detection_frames += 1
                
                if detection_frames >= required_frames:
                    break
                    
            except rospy.ROSException:
                rospy.logwarn("⚠️ [单靶检测] AR数据获取失败")
                continue
        
        # 判断结果
        single_exists = single_count >= required_frames * confirmation_rate
        
        if single_exists:
            rospy.loginfo("✅ [单靶检测] 确认单靶存在 (检测到{}/{}帧)".format(single_count, detection_frames))
        else:
            rospy.logwarn("❌ [单靶检测] 未检测到单靶 (检测到{}/{}帧)".format(single_count, detection_frames))
        
        return single_exists

    def detect_triple_target(self, timeout=5.0):
        """检测三靶存在性（3个AR码）"""
        triple_count = 0
        detection_frames = 0
        required_frames = 5  # 连续5帧确认
        confirmation_rate = 0.8  # 80%确认率
        
        rospy.loginfo("🔍 [三靶检测] 开始检测三靶区域...")
        start_time = time.time()
        
        while time.time() - start_time < timeout:
            try:
                markers = rospy.wait_for_message('/ar_pose_marker', AlvarMarkers, timeout=0.5)
                marker_count = len(markers.markers)
                
                if marker_count == 3:
                    triple_count += 1
                    rospy.loginfo("🎯 [三靶检测] 检测到3个AR码")
                else:
                    rospy.loginfo("⚠️ [三靶检测] 检测到{}个AR码，期望3个".format(marker_count))
                
                detection_frames += 1
                
                if detection_frames >= required_frames:
                    break
                    
            except rospy.ROSException:
                rospy.logwarn("⚠️ [三靶检测] AR数据获取失败")
                continue
        
        # 判断结果
        triple_exists = triple_count >= required_frames * confirmation_rate
        
        if triple_exists:
            rospy.loginfo("✅ [三靶检测] 确认三靶存在 (检测到{}/{}帧)".format(triple_count, detection_frames))
        else:
            rospy.logwarn("❌ [三靶检测] 未检测到三靶 (检测到{}/{}帧)".format(triple_count, detection_frames))
        
        return triple_exists

    # =================== 单靶射击策略 ===================
    def handle_single_target_shooting(self, marker):
        """单靶射击 - 静止靶，直接AR码瞄准射击"""
        
        # 基础检查：必须是单靶目标ID
        if not self.shooting_active or marker.id != self.current_target_id:
            return
        
        if self.current_target_type != 'single_target_1' and self.current_target_type != 'single_target_2':
            return
        
        strategy = {
            'type': 'static_target',
            'tolerance': Yaw_th,
            'adjustment_speed': 1.0
        }
        
        raw_ar_x = marker.pose.pose.position.x
        compensated_ar_x = raw_ar_x - self.navi.ar_offset_x
        ar_x_abs = abs(compensated_ar_x)
        current_time = rospy.get_time()
        dt = current_time - self.last_time
        self.last_time = current_time
        
        rospy.loginfo("🎯 [单靶射击] {}号目标: AR原始偏移={:.4f}, 补偿后偏移={:.4f}, 阈值={:.4f}".format(
            marker.id, raw_ar_x, compensated_ar_x, strategy['tolerance']))
        
        if ar_x_abs >= strategy['tolerance']:
            # PID控制瞄准
            angular_z = self.angle_controller.update(compensated_ar_x, dt)
            msg = Twist()
            msg.angular.z = -angular_z
            self.navi.pub.publish(msg)
            rospy.loginfo("🔄 [单靶射击] 瞄准调整: 偏移={:.4f}, 角速度={:.4f}".format(compensated_ar_x, angular_z))
        else:
            # 瞄准完成，射击
            rospy.loginfo("✅ [单靶射击] 瞄准完成，开始射击")
            self.fire_shot()
            self.shooting_completed = True
            self.shooting_active = False
            rospy.loginfo("✅ [单靶射击] {}号目标射击完成".format(marker.id))

    # =================== 三靶射击策略 ===================
    def handle_triple_target_shooting(self, marker):
        """三靶射击 - 静止靶，只打指定的那一个目标"""
        
        # 基础检查：必须是三靶目标ID
        if not self.shooting_active or marker.id != self.current_target_id:
            return
        
        if self.current_target_type != 'triple_target_1' and self.current_target_type != 'triple_target_2':
            return
        
        strategy = {
            'type': 'static_target',
            'tolerance': Yaw_th,
            'adjustment_speed': 1.0
        }
        
        raw_ar_x = marker.pose.pose.position.x
        compensated_ar_x = raw_ar_x - self.navi.ar_offset_x
        ar_x_abs = abs(compensated_ar_x)
        current_time = rospy.get_time()
        dt = current_time - self.last_time
        self.last_time = current_time
        
        rospy.loginfo("🎯 [三靶射击] {}号目标: AR原始偏移={:.4f}, 补偿后偏移={:.4f}, 阈值={:.4f}".format(
            marker.id, raw_ar_x, compensated_ar_x, strategy['tolerance']))
        
        if ar_x_abs >= strategy['tolerance']:
            # PID控制瞄准
            angular_z = self.angle_controller.update(compensated_ar_x, dt)
            msg = Twist()
            msg.angular.z = -angular_z
            self.navi.pub.publish(msg)
            rospy.loginfo("🔄 [三靶射击] 瞄准调整: 偏移={:.4f}, 角速度={:.4f}".format(compensated_ar_x, angular_z))
        else:
            # 瞄准完成，射击
            rospy.loginfo("✅ [三靶射击] 瞄准完成，开始射击")
            self.fire_shot()
            self.shooting_completed = True
            self.shooting_active = False
            rospy.loginfo("✅ [三靶射击] {}号目标射击完成".format(marker.id))

    # =================== 移动靶策略 ===================
    def handle_moving_target_shooting(self, marker):
        """移动靶 - 修正版：根据第一次射击结果决定第二次射击（ID范围1-8号）"""
        
        # 基础检查：必须是移动靶ID范围（1-8号）
        if not (1 <= marker.id <= 8):
            return

        #if self.navi.flog != 3 or self.current_target_type != 'moving_target':
            #return

        strategy = {
            'type': 'predictive_shot',
            'required_frames': 1,
            'tolerance': 0.060,
            'max_wait_time': 20,
            'adjustment_speed': 1.0,
            'prediction_enabled': True,
            'min_shot_interval': 1.5
        }
        
        ar_x = marker.pose.pose.position.x
        ar_y = marker.pose.pose.position.y
        current_time = time.time()

        # 记录位置历史用于速度估算
        self.position_history.append((current_time, ar_x))
        if len(self.position_history) > 10:
            self.position_history = self.position_history[-8:]

        # 速度估算（保持原有逻辑）
        if len(self.position_history) >= 3:
            recent_positions = self.position_history[-3:]
            velocities = []
            for i in range(1, len(recent_positions)):
                dt = recent_positions[i][0] - recent_positions[i-1][0]
                dx = recent_positions[i][1] - recent_positions[i-1][1]
                if dt > 0:
                    velocities.append(dx / dt)
            if velocities:
                self.velocity_estimate = sum(velocities) / len(velocities)

        # 预测射击位置
        prediction_delay = 0.11
        predicted_x = ar_x + self.velocity_estimate * prediction_delay
        should_shoot = abs(predicted_x) < strategy['tolerance']

        # 检查射击间隔
        time_since_last_shot = current_time - self.last_shot_time
        base_interval_ok = time_since_last_shot > strategy.get('min_shot_interval', 1.5)

        rospy.loginfo("🎯 [移动靶] {}号射击检查: 当前X={:.3f}, 预测X={:.3f}, 满足条件={}".format(
            marker.id, ar_x, predicted_x, should_shoot))

        if should_shoot and base_interval_ok:
            # 第一组射击逻辑
            if not self.has_fired_first_shot_moving:
                rospy.loginfo("🔫 [移动靶] 第一组射击！X:{:.3f}, Y:{:.3f}".format(ar_x, ar_y))
                self.navi.fire_shot()  # 第1发
                self.navi.fire_shot()  # 第2发
                self.last_shot_time = current_time
                self.has_fired_first_shot_moving = True
                
                # 等待1-2秒让子弹飞行并观察结果
                rospy.sleep(1.5)
                
                # 🟢 关键修改：检测目标是否还存在
                target_still_exists = self.check_target_exists(self.navi.moving_target)
                
                if not target_still_exists:
                    rospy.loginfo("✅ 目标已被击倒，跳过第二组射击")
                    self.navi.flog = 4  # 直接标记完成
                    self.shooting_completed = True  # 设置射击完成
                    self.shooting_active = False    # 停止射击
                    return
                else:
                    rospy.loginfo("🔄 目标仍存在，准备第二组射击...")
                    # 继续等待下一次射击机会
                    return
                    
            # 第二组射击逻辑（只在目标仍然存在时执行）
            elif self.has_fired_first_shot_moving:
                # 🟢 关键修改：再次确认目标是否存在
                if not self.check_target_exists(self.navi.moving_target):
                    rospy.loginfo("✅ 目标在第二组射击前已消失，结束射击")
                    self.navi.flog = 4
                    self.has_fired_first_shot_moving = False
                    self.shooting_completed = True  # 设置射击完成
                    self.shooting_active = False    # 停止射击
                    return
                
                # 检查第二组射击的时间间隔
                second_shot_interval_ok = current_time - self.last_shot_time > 0.5
                
                # 重新计算预测位置
                predicted_x_latest = ar_x + self.velocity_estimate * 0.11
                should_shoot_latest = abs(predicted_x_latest) < strategy['tolerance']
                
                rospy.loginfo("🎯 [移动靶] 第二组射击检查: 当前X={:.3f}, 预测X={:.3f}, 间隔={:.1f}s".format(
                    ar_x, predicted_x_latest, current_time - self.last_shot_time))
                
                if second_shot_interval_ok and should_shoot_latest:
                    rospy.loginfo("🔫 [移动靶] 第二组射击！目标仍存在")
                    self.navi.fire_shot()  # 第3发
                    self.navi.fire_shot()  # 第4发
                    self.last_shot_time = current_time
                    self.navi.flog = 4
                    self.has_fired_first_shot_moving = False
                    self.shooting_completed = True  # 设置射击完成
                    self.shooting_active = False    # 停止射击
                else:
                    rospy.loginfo("⚠️ 第二次射击条件未满足，继续调整...")
                    # 继续跟踪调整
                    if abs(ar_x) >= strategy['tolerance']:
                        msg = Twist()
                        msg.angular.z = -strategy['adjustment_speed'] * ar_x
                        self.navi.pub.publish(msg)
        else:
            # 未满足射击条件时，继续跟踪调整
            if abs(ar_x) >= strategy['tolerance']:
                msg = Twist()
                msg.angular.z = -strategy['adjustment_speed'] * ar_x
                self.navi.pub.publish(msg)

# =================== PID控制器 ===================
class PIController:
    """PI控制器"""
    def __init__(self, kp, ki, min_output, max_output):
        self.kp = kp  
        self.ki = ki  
        self.min_output = min_output  
        self.max_output = max_output  
        self.integral = 0  
        
    def update(self, error, dt):
        self.integral += error * dt
        self.integral = max(self.min_output/self.ki, min(self.max_output/self.ki, self.integral))
        output = self.kp * error + self.ki * self.integral
        return max(self.min_output, min(self.max_output, output))

# =================== 主导航类 ===================
class NavigationDemo:
    """主导航类 - 重构后的版本"""

    def __init__(self, ar_offset_x=-0.1): 
        # 基础组件初始化
        self.set_pose_pub = rospy.Publisher('/initialpose', PoseWithCovarianceStamped, queue_size=5)
        self.move_base = actionlib.SimpleActionClient("move_base", MoveBaseAction)
        self.move_base.wait_for_server(rospy.Duration(60))
        self.pub = rospy.Publisher("/cmd_vel", Twist, queue_size=1000)
        
        # 设置全局膨胀层参数
        self.setup_global_inflation_layer()
        
        # AR偏移补偿
        self.ar_offset_x = ar_offset_x  

        # 初始化控制器
        self.continuous_controller = ContinuousMoveController(self)
        self.shooting_controller = ShootingController(self)
        
        # 初始化时间记录器
        self.time_recorder = SimpleTimeRecorder()
        
        # 射击任务相关变量
        self.rotating_target = None
        self.moving_target = None
        
        # 新增：单靶、三靶、移动靶目标
        self.single_target = None
        self.triple_target = None
        
        # 射击状态控制
        self.flog = 0
        self.shoot_flog = False
        
        # 订阅者
        self.ar_sub = rospy.Subscriber('/ar_pose_marker', AlvarMarkers, self.ar_cb)
        self.find_sub = rospy.Subscriber('/object_position', Point, self.find_cb)
        
        # 机器人坐标信息
        self.current_x = 0.0
        self.current_y = 0.0
        self.current_z = 0.0
        self.yaw = 0.0
        
        # 雷达数据
        self.x_f = 0.0
        self.x_b = 0.0
        self.y_l = 0.0
        self.y_r = 0.0
        
        # 滤波后的雷达数据
        self.filtered_x_f = 0.0
        self.filtered_x_b = 0.0
        self.filtered_y_l = 0.0
        self.filtered_y_r = 0.0
        self.laser_filter_alpha = 0.3
        
        # 订阅雷达数据
        self.laser_sub = rospy.Subscriber('/scan_filtered', LaserScan, self.handle_laserscan, queue_size=7)
        
        # 初始化TF监听器
        self.tf_listener = tf.TransformListener()
        
        # 启动坐标更新线程
        self.pose_thread = threading.Thread(target=self.continuous_pose_update)
        self.pose_thread.daemon = True
        self.pose_thread.start()

    def setup_global_inflation_layer(self):
        """设置全局统一的膨胀层参数"""
        try:
            # 禁用全局与局部代价地图的膨胀层
            #rospy.set_param('/move_base/global_costmap/inflation_layer/enabled', False)
            rospy.set_param('/move_base/local_costmap/inflation_layer/enabled', False)

            # 可选：清理可能已有的膨胀层参数，避免残留影响（不影响禁用生效）
            # rospy.delete_param('/move_base/global_costmap/inflation_layer')
            # rospy.delete_param('/move_base/local_costmap/inflation_layer')

            rospy.loginfo("✅ 尚未用全局与局部代价地图的膨胀层 (inflation_layer)")
            
        except Exception as e:
            rospy.logwarn("⚠️ 全局膨胀层参数设置失败: {}".format(e))

    def continuous_pose_update(self):
        """持续更新机器人位置"""
        rate = rospy.Rate(10)
        while not rospy.is_shutdown():
            try:
                (trans, rot) = self.tf_listener.lookupTransform("map", "base_link", rospy.Time(0))
                self.current_x = trans[0]
                self.current_y = trans[1]
                self.current_z = trans[2]
                euler = tf.transformations.euler_from_quaternion(rot)
                self.yaw = euler[2]
            except:
                rospy.logwarn_throttle(5, "TF查询失败，等待transform可用...")
            rate.sleep()
    
    def ar_cb(self, data):
        """AR码回调函数 - 根据目标类型分发到不同的射击处理"""
        if self.shooting_controller.shooting_active:
            for marker in data.markers:
                # 根据当前射击目标类型分发
                if self.shooting_controller.current_target_type == 'moving_target':
                    # 移动靶射击
                    self.shooting_controller.handle_moving_target_shooting(marker)
                elif self.shooting_controller.current_target_type in ['single_target_1', 'single_target_2']:
                    # 单靶射击
                    self.shooting_controller.handle_single_target_shooting(marker)
                elif self.shooting_controller.current_target_type in ['triple_target_1', 'triple_target_2']:
                    # 三靶射击
                    self.shooting_controller.handle_triple_target_shooting(marker)
                else:
                    # 其他情况（环形靶等）
                    self.shooting_controller.handle_ar_marker_shooting(marker)
    
    def find_cb(self, data):
        """🆕 物体检测射击回调函数 - 支持图片检测"""
        
        if self.shooting_controller.shooting_active:
            # 根据目标类型分发到不同的处理函数
            if self.shooting_controller.current_target_type == 'ring_target':
                self.shooting_controller.handle_ring_target_shooting(data)
            elif self.shooting_controller.current_target_type in ['single_target_1', 'single_target_2']:
                # 🆕 单靶使用图片检测射击
                self.shooting_controller.handle_image_target_shooting(data)
            elif self.shooting_controller.current_target_type in ['triple_target_1', 'triple_target_2']:
                # 🆕 三靶使用图片检测射击
                self.shooting_controller.handle_image_target_shooting(data)
            else:
                rospy.logwarn("⚠️ [物体检测] 未知目标类型: {}".format(self.shooting_controller.current_target_type))

    def handle_laserscan(self, scan):
        """处理雷达数据"""
        if len(scan.ranges) >= 720:
            angle_resolution = 0.5

            # 获取原始数据，前后左右的
            raw_x_f = self.get_valid_distance(scan, 360, 1, angle_resolution)
            raw_x_b = self.get_valid_distance(scan, 0, 1, angle_resolution)
            raw_y_l = self.get_valid_distance(scan, 540, -1, angle_resolution)
            raw_y_r = self.get_valid_distance(scan, 180, 1, angle_resolution)

            # 更新原始数据
            self.x_f = raw_x_f
            self.x_b = raw_x_b
            self.y_l = raw_y_l
            self.y_r = raw_y_r

            # 低通滤波
            if not hasattr(self, 'filtered_x_f') or self.filtered_x_f == 0:
                self.filtered_x_f = raw_x_f
                self.filtered_x_b = raw_x_b
                self.filtered_y_l = raw_y_l
                self.filtered_y_r = raw_y_r
            else:
                alpha = self.laser_filter_alpha
                self.filtered_x_f = alpha * raw_x_f + (1 - alpha) * self.filtered_x_f
                self.filtered_x_b = alpha * raw_x_b + (1 - alpha) * self.filtered_x_b
                self.filtered_y_l = alpha * raw_y_l + (1 - alpha) * self.filtered_y_l
                self.filtered_y_r = alpha * raw_y_r + (1 - alpha) * self.filtered_y_r

    def get_valid_distance(self, scan, start_index, direction, angle_resolution):
        """获取有效的雷达距离数据"""
        max_search = 60
        for i in range(max_search):
            index = (start_index + i * direction) % len(scan.ranges)
            if scan.ranges[index] != float('inf') and scan.ranges[index] > 0.02:
                distance = scan.ranges[index]
                angle = math.radians(i * angle_resolution)
                return distance * math.cos(angle)
        return 10.0


    def continuous_move_through_waypoints(self, waypoints, final_action=None):
        """连续经过多个路径点"""
        rospy.loginfo("🔄 开始连续移动，经过{}个路径点".format(len(waypoints)))

        # 使用连续移动控制器处理路径点
        if final_action:
            self.continuous_controller.move_through_waypoints(waypoints, final_action)

            # 如果最后是射击点，执行射击
            if final_action in ["ring_target", "single_target_1", "single_target_2", 
                               "triple_target_1", "triple_target_2", "moving_target"]:
                rospy.loginfo("🔍 [射击点检查] 检测到射击点: {}".format(final_action))
                final_position = waypoints[-1]
                rospy.loginfo("🔍 [射击点检查] 开始精确接近: {}".format(final_position))
                self.precise_approach_for_shooting(final_position, final_action)
                rospy.loginfo("🔍 [射击点检查] 开始执行射击序列: {}".format(final_action))
                self.execute_shooting_sequence(final_action)
                rospy.loginfo("🔍 [射击点检查] 射击序列执行完成: {}".format(final_action))
        else:
            # 只是经过路径点，不射击
            for i, waypoint in enumerate(waypoints):
                if i == len(waypoints) - 1:
                    # 最后一个点精确到达
                    self.continuous_controller.continuous_move_to_area(waypoint, "最终点位")
                else:
                    # 中间点快速通过
                    self.continuous_controller.send_area_goal(waypoint)
                    self.continuous_controller.monitor_pass_through(waypoint)

    def precise_approach_for_shooting(self, target_position, target_type):
        """射击精确接近"""
        rospy.loginfo("🎯 开始射击精确接近: {} for {}".format(target_position, target_type))

        # 根据目标类型设置不同的微调参数
        if target_type == "ring_target":
            back_distance = 0.57
            left_distance = -0.5
            target_yaw = 90.0
            timeout = 80
        elif target_type == "single_target_1":
            back_distance = 0.54
            left_distance = 0.36
            target_yaw = 180.0
            timeout = 80
        elif target_type == "single_target_2":
            back_distance = 0.54
            left_distance = 0.48
            target_yaw = 90.0
            timeout = 80
        elif target_type == "triple_target_1":
            back_distance = 0.54
            left_distance = -0.34
            target_yaw = 180.0
            timeout = 80
        elif target_type == "triple_target_2":
            back_distance = 0.45
            left_distance = -0.10
            target_yaw = 270.0
            timeout = 80
        elif target_type == "moving_target":
            back_distance = 0.52
            left_distance = -0.24
            target_yaw = 90.0
            timeout = 80
        elif target_type == "final_target":
            back_distance = 0.37
            right_distance = 0.30
            target_yaw = 0.0
            timeout = 100

        # 使用PID微调系统
        if target_type in ["ring_target", "single_target_1", "single_target_2", 
                          "triple_target_1", "triple_target_2", "moving_target"]:
            success = self.simple_pid_approach(
                target_yaw=target_yaw,
                back_distance=back_distance,
                left_distance=left_distance,
                task_type="continuous_shooting",
                timeout=timeout
            )
        else:
            # 终点微调
            success = self.simple_pid_approach(
                target_yaw=target_yaw,
                back_distance=back_distance,
                right_distance=right_distance,
                task_type="continuous_shooting",
                timeout=timeout
            )

        if success:
            rospy.loginfo("✅ 射击精确接近完成")
        else:
            rospy.logwarn("⚠️ 射击精确接近超时，使用当前位置继续")

    def execute_shooting_sequence(self, target_type):
        """执行完整的射击序列"""
        rospy.loginfo("🔍 [调用链检查] execute_shooting_sequence 被调用，target_type={}".format(target_type))
        rospy.loginfo("🎯 开始智能射击: {}".format(target_type))

        # 添加状态变量检查
        rospy.loginfo("🔍 [状态检查] 射击前状态: shoot_flog={}, flog={}".format(self.shoot_flog, self.flog))
        rospy.loginfo("🔍 [状态检查] 射击控制器状态: shooting_active={}, target_type={}".format(
            self.shooting_controller.shooting_active, self.shooting_controller.current_target_type))

        # 根据目标类型确定目标ID
        target_id_map = {
            "ring_target": 1,
            "single_target_1": self.single_target,
            "single_target_2": self.single_target,
            "triple_target_1": self.triple_target,
            "triple_target_2": self.triple_target,
            "moving_target": self.moving_target
        }
        
        target_id = target_id_map.get(target_type, 1)
        rospy.loginfo("🔍 [参数传递检查] 目标ID映射: target_type={}, target_id={}".format(target_type, target_id))
        rospy.loginfo("🔍 [参数传递检查] 目标ID映射表: {}".format(target_id_map))
        
        # 启动射击控制器
        try:
            rospy.loginfo("🔍 [异常检查] 开始启动射击控制器...")
            self.shooting_controller.start_shooting_sequence(target_id, target_type)
            rospy.loginfo("🔍 [异常检查] 射击控制器启动成功")
        except Exception as e:
            rospy.logerr("❌ [异常检查] 射击控制器启动失败: {}".format(e))
            return
        
        # 添加启动后状态检查
        rospy.loginfo("🔍 [状态检查] 射击启动后状态: shoot_flog={}, flog={}".format(self.shoot_flog, self.flog))
        rospy.loginfo("🔍 [状态检查] 射击控制器状态: shooting_active={}, target_type={}".format(
            self.shooting_controller.shooting_active, self.shooting_controller.current_target_type))
        
        # 调用综合调试函数
        self.debug_shooting_status()

        # 等待射击完成
        rospy.loginfo("🔍 [状态跟踪] 开始等待射击完成...")
        rate = rospy.Rate(10)
        timeout_count = 0
        max_timeout = 300  # 30秒超时
        
        while not rospy.is_shutdown() and timeout_count < max_timeout:
            # 每10次循环检查一次状态
            if timeout_count % 10 == 0:
                rospy.loginfo("🔍 [状态跟踪] 等待中... 计数:{}, 射击完成:{}, 射击激活:{}".format(
                    timeout_count, self.shooting_controller.is_shooting_completed(), 
                    self.shooting_controller.shooting_active))
            
            if self.shooting_controller.is_shooting_completed():
                rospy.loginfo("✅ {}射击完成！".format(target_type))
                break
            timeout_count += 1
            rate.sleep()

        # 停止射击并重置状态
        self.shooting_controller.stop_shooting_sequence()

        # 确保机器人停止
        self.pub.publish(Twist())

        # 短暂停顿确保状态稳定
        rospy.sleep(0.5)

    def fire_shot(self):
        """发射子弹"""
        try:
            if ser:
                ser.write(b'\x55\x01\x12\x00\x00\x00\x01\x69')
                rospy.loginfo("🔫 射击启动 (偏移补偿: %.2f)" % self.ar_offset_x)
                rospy.sleep(0.1)
                ser.write(b'\x55\x01\x11\x00\x00\x00\x01\x68')
                rospy.loginfo("🔫 射击停止")
        except Exception as e:
            rospy.logerr("❌ 射击失败: %s", e)

    def debug_shooting_status(self):
        """调试射击状态"""
        rospy.loginfo("🔍 [综合调试] 当前射击状态:")
        rospy.loginfo("  - shoot_flog: {}".format(self.shoot_flog))
        rospy.loginfo("  - flog: {}".format(self.flog))
        rospy.loginfo("  - shooting_active: {}".format(self.shooting_controller.shooting_active))
        rospy.loginfo("  - current_target_type: {}".format(self.shooting_controller.current_target_type))
        rospy.loginfo("  - current_target_id: {}".format(self.shooting_controller.current_target_id))
        rospy.loginfo("  - shooting_completed: {}".format(self.shooting_controller.shooting_completed))

    def simple_pid_approach(self, target_yaw, front_distance=None, left_distance=None,
                            right_distance=None, back_distance=None, task_type="shooting", timeout=300):
        """分阶段PID微调：先角度，后距离"""
        
        rospy.loginfo("🎯 开始分阶段PID微调 -> [朝向: %s°, 前: %s, 左: %s, 右: %s, 后: %s]",
                      str(target_yaw) if target_yaw is not None else "None", 
                      str(front_distance) if front_distance is not None else "None",
                      str(left_distance) if left_distance is not None else "None", 
                      str(right_distance) if right_distance is not None else "None", 
                      str(back_distance) if back_distance is not None else "None")
        
        # 阶段1：角度控制
        if target_yaw is not None:
            rospy.loginfo("🔄 阶段1：角度调整到 {}°".format(target_yaw))
            angle_success = self.angle_only_control(target_yaw, timeout=timeout//2)
        else:
            rospy.loginfo("🔄 阶段1：跳过角度调整（目标角度为None）")
            angle_success = True
        
        if not angle_success:
            rospy.logwarn("⚠️ 角度调整超时，停止微调")
            self.pub.publish(Twist())
            return False
        
        # 阶段2：距离控制
        rospy.loginfo("📏 阶段2：距离调整")
        distance_success = self.distance_only_control(front_distance, left_distance, 
                                                   right_distance, back_distance, timeout=timeout//2)
        
        if distance_success:
            rospy.loginfo("✅ 分阶段PID微调成功完成！")
        else:
            rospy.logwarn("⚠️ 距离调整超时，但角度已调整完成")
        
        return distance_success

    def angle_only_control(self, target_yaw, timeout=150):
        """只控制角度"""
        count = 0
        time_count = 0
        rate = rospy.Rate(7)  # 7Hz控制频率
        
        rospy.loginfo("🔄 开始角度控制，目标角度: {}°".format(target_yaw))
        
        while not rospy.is_shutdown() and time_count < timeout:
            try:
                # 更新机器人姿态
                (trans, rot) = self.tf_listener.lookupTransform("map", "base_link", rospy.Time(0))
                self.current_x = trans[0]
                self.current_y = trans[1]
                euler = tf.transformations.euler_from_quaternion(rot)
                self.yaw = euler[2]
            except:
                pass
            
            # 创建速度命令 - 只控制角度
            speed = Twist()
            speed.linear.x = 0
            speed.linear.y = 0
            
            # 角度控制
            p_pid = self.p_pid_cal(target_yaw, self.yaw)
            speed.angular.z = p_pid / 180.0 * 3.14159265359
            
            # 发布速度命令
            self.pub.publish(speed)
            
            # 检查角度误差
            current_deg = (self.yaw / 3.1415926 * 180 + 180) % 360
            angle_error = abs(target_yaw - current_deg)
            if angle_error > 180:
                angle_error = 360 - angle_error
            angle_ok = angle_error <= 3
            
            # 更新稳定计数
            if angle_ok:
                count += 1
                if count >= 3:  # 连续3次稳定就停止
                    speed.linear.x = 0
                    speed.linear.y = 0
                    speed.angular.z = 0
                    self.pub.publish(speed)
                    rospy.loginfo("✅ 角度控制成功完成！当前角度: {:.1f}°，用时: {:.2f}秒".format(current_deg, time_count / 7.0))
                    return True
            else:
                count = 0
            
            # 调试输出
            if time_count % 7 == 0:
                rospy.loginfo("🔄 角度控制 - 目标:{}° 当前:{:.1f}° 误差:{:.1f}° 稳定:{}/3".format(
                    target_yaw, current_deg, angle_error, count))
            
            time_count += 1
            rate.sleep()
        
        # 超时处理
        rospy.logwarn("⏰ 角度控制超时，停止调整")
        self.pub.publish(Twist())
        return False

    def distance_only_control(self, front_distance, left_distance, right_distance, back_distance, timeout=150):
        """只控制距离"""
        count = 0
        time_count = 0
        rate = rospy.Rate(7)  # 7Hz控制频率
        
        rospy.loginfo("📏 开始距离控制")
        
        while not rospy.is_shutdown() and time_count < timeout:
            try:
                # 更新机器人姿态
                (trans, rot) = self.tf_listener.lookupTransform("map", "base_link", rospy.Time(0))
                self.current_x = trans[0]
                self.current_y = trans[1]
                euler = tf.transformations.euler_from_quaternion(rot)
                self.yaw = euler[2]
            except:
                pass
            
            # 创建速度命令 - 只控制距离
            speed = Twist()
            speed.angular.z = 0  # 角度已稳定，不再调整
            
            # 位置控制
            wich_x = 0
            wich_y = 0
            
            # 前后方向控制
            if front_distance is not None and front_distance > 0:
                pid_x = self.w_pid_cal(front_distance, self.filtered_x_f)
                wich_x = self.filtered_x_f
                speed.linear.x = pid_x
            elif back_distance is not None and back_distance > 0:
                pid_x = self.w_pid_cal(back_distance, self.filtered_x_b)
                wich_x = self.filtered_x_b
                speed.linear.x = -pid_x
            
            # 左右方向控制
            if left_distance is not None and left_distance > 0:
                pid_y = self.w_pid_cal(left_distance, self.filtered_y_l)
                wich_y = self.filtered_y_l
                speed.linear.y = pid_y
            elif right_distance is not None and right_distance > 0:
                pid_y = self.w_pid_cal(right_distance, self.filtered_y_r)
                wich_y = self.filtered_y_r
                speed.linear.y = -pid_y
            
            # 发布速度命令
            self.pub.publish(speed)
            
            # 检查位置误差
            position_ok = True
            
            if front_distance is not None:
                position_ok = position_ok and abs(wich_x - front_distance) <= 0.03
            if back_distance is not None:
                position_ok = position_ok and abs(wich_x - back_distance) <= 0.03
            if left_distance is not None:
                position_ok = position_ok and abs(wich_y - left_distance) <= 0.03
            if right_distance is not None:
                position_ok = position_ok and abs(wich_y - right_distance) <= 0.03
            
            # 更新稳定计数
            if position_ok:
                count += 1
                if count >= 3:  # 连续3次稳定就停止
                    speed.linear.x = 0
                    speed.linear.y = 0
                    speed.angular.z = 0
                    self.pub.publish(speed)
                    rospy.loginfo("✅ 距离控制成功完成！用时: {:.2f}秒".format(time_count / 7.0))
                    return True
            else:
                count = 0
            
            # 调试输出
            if time_count % 7 == 0:
                error_info = []
                if back_distance is not None:
                    error_info.append("后方目标:{:.3f} 当前:{:.3f} 误差:{:.3f}".format(
                        back_distance, wich_x, abs(wich_x - back_distance)))
                if right_distance is not None:
                    error_info.append("右侧目标:{:.3f} 当前:{:.3f} 误差:{:.3f}".format(
                        right_distance, wich_y, abs(wich_y - right_distance)))
                rospy.loginfo("📏 距离控制 - {} 稳定:{}/3".format(" ".join(error_info), count))
            
            time_count += 1
            rate.sleep()
        
        # 超时处理
        rospy.logwarn("⏰ 距离控制超时，停止调整")
        self.pub.publish(Twist())
        return False

    def w_pid_cal(self, target, dis):
        """线性位置PID计算"""
        e = dis - target
        # 简化的PID计算
        pid = 1.0 * e  # 只使用比例项
        return pid

    def p_pid_cal(self, target, pose):
        """角度PID计算"""
        true_pose = (pose / math.pi * 180.0 + 180.0) % 360
        if target == 0:
            if 0 < true_pose < 180:
                target = 0
            if 180 < true_pose < 360:
                target = 360
        e = true_pose - target
        # 简化的PID计算
        pid = -4 * e  # 只使用比例项
        return pid

    def goto_basic(self, goal_position):
        """基础导航函数"""
        rospy.loginfo("🚀 开始基础导航到目标点: [%.2f, %.2f, %.1f°]",
                      goal_position[0], goal_position[1], goal_position[2])

        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = 'map'
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x = goal_position[0]
        goal.target_pose.pose.position.y = goal_position[1]
        goal.target_pose.pose.position.z = 0.0
        quat = transformations.quaternion_from_euler(0, 0, math.radians(goal_position[2]))
        goal.target_pose.pose.orientation.x = quat[0]
        goal.target_pose.pose.orientation.y = quat[1]
        goal.target_pose.pose.orientation.z = quat[2]
        goal.target_pose.pose.orientation.w = quat[3]
        self.move_base.send_goal(goal)
        result = self.move_base.wait_for_result()

        if result:
            state = self.move_base.get_state()
            success = state == GoalStatus.SUCCEEDED
            if success:
                rospy.loginfo("✅ 基础导航成功到达")
            else:
                rospy.logwarn("❌ 基础导航失败，状态: %d", state)
            return success
        else:
            self.move_base.cancel_goal()
            rospy.logwarn("⏰ 基础导航超时，取消目标")
            return False

    def set_pose(self, p):
        """设置机器人初始位置"""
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

    def end(self):
        """结束程序"""
        msg = Twist()
        msg.linear.x = 0
        msg.linear.y = 0
        msg.linear.z = 0.0
        msg.angular.x = 0.0
        msg.angular.y = 0.0
        msg.angular.z = 0.0
        
        time_count = 0
        while time_count < 15:
            self.pub.publish(msg)
            rospy.sleep(0.1)
            time_count += 1
        rospy.loginfo("比赛结束")

if __name__ == "__main__":
    rospy.init_node('navigation_demo', anonymous=True)
    r = rospy.Rate(20)
    navi = NavigationDemo()

    # 等待所有服务就绪
    rospy.loginfo("=== 🎯 连续移动射击程序启动 ===")
    rospy.loginfo("等待3秒确保所有服务就绪...")
    rospy.sleep(3)

    # =================== 🎯 手动启动流程 ===================
    rospy.loginfo("🎯 开始手动启动...")

    # 手动启动
    rospy.loginfo("按回车键开始...")
    raw_input()

    # 开始比赛计时
    navi.time_recorder.start_competition()
    rospy.loginfo("===== 🎯 连续移动射击任务开始 =====")
    rospy.sleep(4)
    
    # 手动输入三个数字作为打击目标
    rospy.loginfo("请输入三个数字，作为单靶、三靶和移动靶的打击目标")
    try:
        single_target_input = raw_input("请输入单靶目标ID (1-8): ")
        triple_target_input = raw_input("请输入三靶目标ID (1-8): ")
        moving_target_input = raw_input("请输入移动靶目标ID (1-8): ")
        
        # 转换为整数并存储
        navi.single_target = int(single_target_input)
        navi.triple_target = int(triple_target_input)
        navi.moving_target = int(moving_target_input)
        
        rospy.loginfo("✅ 目标设置完成:")
        rospy.loginfo("   单靶目标: {}号".format(navi.single_target))
        rospy.loginfo("   三靶目标: {}号".format(navi.triple_target))
        rospy.loginfo("   移动靶目标: {}号".format(navi.moving_target))
        
    except ValueError:
        rospy.logerr("❌ 输入格式错误，使用默认目标")
        navi.single_target = 1  # 默认单靶1号
        navi.triple_target = 2  # 默认三靶2号
        navi.moving_target = 6  # 默认移动靶6号
        rospy.loginfo("使用默认目标: 单靶{}号, 三靶{}号, 移动靶{}号".format(
            navi.single_target, navi.triple_target, navi.moving_target))

    rospy.loginfo("✅ 目标设置完成，开始执行连续移动射击任务")
    rospy.loginfo("🎯 目标: 单靶{}号, 三靶{}号, 移动靶{}号".format(navi.single_target, navi.triple_target, navi.moving_target))

    # =================== 🎯 目标点坐标定义 ===================
    # 请根据实际场地调整以下坐标值#包含中间结点的
    ring_target = [0.43, -0.42, 90.0]          # 环形靶坐标 [x, y, angle]
    single_target_1 = [0.50, -0.45, 0.0]      # 单靶位置1坐标
    single_target_2 = [1.24, -0.50, 90.0]      # 单靶位置2坐标
    triple_target_1 = [1.65, -1.25, 0.0]      # 三靶位置1坐标
    triple_target_2 = [2.11, -0.89, -90.0]      # 三靶位置2坐标
    moving_target = [3.2, -0.25, 90.0]        # 移动靶坐标
    final_target = [3.0, -0.15, 0.0]         # 终点坐标

    # =================== 🎯 主任务执行逻辑 ===================
    try:
        # 1. 环形靶射击
        rospy.loginfo("🔍 [主任务检查] 开始环形靶任务")
        navi.time_recorder.start_phase('ring_target', '环形靶射击')
        waypoints_to_ring = [ring_target]
        rospy.loginfo("🔍 [主任务检查] 调用连续移动，目标: {}".format(waypoints_to_ring))
        navi.continuous_move_through_waypoints(waypoints_to_ring, "ring_target")
        rospy.loginfo("🔍 [主任务检查] 环形靶移动完成")
        navi.time_recorder.end_phase('ring_target', '环形靶射击')
        
        # 2. 单靶检测和射击
        rospy.loginfo("🎯 开始单靶任务")
        navi.time_recorder.start_phase('single_target', '单靶检测射击')
        
        # 2.1 到single_target_1检测
        waypoints_to_single1 = [single_target_1]
        navi.continuous_move_through_waypoints(waypoints_to_single1, "single_target_1")
        
        # 2.2 🆕 使用新的图片检测逻辑 - 检测112.jpg
        if navi.shooting_controller.detect_single_target_new():
            rospy.loginfo("✅ 在single_target_1检测到112.jpg，开始AR射击")
            # 到single_target_2但不射击
            waypoints_to_single2 = [single_target_2]
            navi.continuous_move_through_waypoints(waypoints_to_single2, None)
        else:
            rospy.loginfo("❌ 在single_target_1未检测到112.jpg，前往single_target_2进行AR射击")
            # 到single_target_2并射击
            waypoints_to_single2 = [single_target_2]
            navi.continuous_move_through_waypoints(waypoints_to_single2, "single_target_2")
        
        navi.time_recorder.end_phase('single_target', '单靶检测射击')
        
        # 3. 三靶检测和射击
        rospy.loginfo("🎯 开始三靶任务")
        navi.time_recorder.start_phase('triple_target', '三靶检测射击')
        
        # 3.1 到triple_target_1检测
        waypoints_to_triple1 = [triple_target_1]
        navi.continuous_move_through_waypoints(waypoints_to_triple1, "triple_target_1")
        
        # 3.2 🆕 使用新的图片检测逻辑 - 检测111.jpg
        if navi.shooting_controller.detect_triple_target_new():
            rospy.loginfo("✅ 在triple_target_1检测到111.jpg，开始AR射击")
            # 到triple_target_2但不射击
            waypoints_to_triple2 = [triple_target_2]
            navi.continuous_move_through_waypoints(waypoints_to_triple2, None)
        else:
            rospy.loginfo("❌ 在triple_target_1未检测到111.jpg，前往triple_target_2进行AR射击")
            # 到triple_target_2并射击
            waypoints_to_triple2 = [triple_target_2]
            navi.continuous_move_through_waypoints(waypoints_to_triple2, "triple_target_2")
        
        navi.time_recorder.end_phase('triple_target', '三靶检测射击')
        
        # 4. 移动靶射击
        rospy.loginfo("🎯 开始移动靶任务")
        navi.time_recorder.start_phase('moving_target', '移动靶射击')
        waypoints_to_moving = [moving_target]
        navi.continuous_move_through_waypoints(waypoints_to_moving, "moving_target")
        navi.time_recorder.end_phase('moving_target', '移动靶射击')
        
        # 5. 终点任务
        rospy.loginfo("🎯 开始终点任务")
        navi.time_recorder.start_phase('final_target', '终点任务')
        waypoints_to_final = [final_target]
        navi.continuous_move_through_waypoints(waypoints_to_final, "final_target")
        navi.time_recorder.end_phase('final_target', '终点任务')
        
        # 6. 任务完成
        rospy.loginfo("🎉 所有任务完成！")
        navi.time_recorder.record_event('all_tasks_completed', '所有任务完成')
        
    except Exception as e:
        rospy.logerr("❌ 任务执行出错: {}".format(e))
        navi.time_recorder.record_event('task_error', '任务执行出错: {}'.format(e))

    # 保持程序运行
    while not rospy.is_shutdown():
        r.sleep()
