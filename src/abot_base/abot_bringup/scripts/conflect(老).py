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

    def start_shooting_sequence(self, target_id):
        """开始射击序列"""
        self.current_target_id = target_id
        self.shooting_active = True
        self.shooting_completed = False
        rospy.loginfo("🎯 开始射击序列，目标ID: {}".format(target_id))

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
        
        # 订阅者
        self.ar_sub = rospy.Subscriber('/ar_pose_marker', AlvarMarkers, self.ar_cb)
        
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
            rospy.set_param('/move_base/global_costmap/inflation_layer/enabled', False)
            rospy.set_param('/move_base/local_costmap/inflation_layer/enabled', False)

            # 可选：清理可能已有的膨胀层参数，避免残留影响（不影响禁用生效）
            # rospy.delete_param('/move_base/global_costmap/inflation_layer')
            # rospy.delete_param('/move_base/local_costmap/inflation_layer')

            rospy.loginfo("✅ 已禁用全局与局部代价地图的膨胀层 (inflation_layer)")
            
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
        """AR码回调函数 - 简化版本，只负责分发"""
        if self.shooting_controller.shooting_active:
            for marker in data.markers:
                self.shooting_controller.handle_ar_marker_shooting(marker)

    def handle_laserscan(self, scan):
        """处理雷达数据"""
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

    def continuous_move_to_shoot_point(self, goal_position, point_type="normal"):
        """连续移动到射击点"""
        rospy.loginfo("🎯 连续移动导航到射击点位: {}, 类型: {}".format(goal_position, point_type))

        # 如果是射击点，使用分阶段控制
        if point_type in ["ring_target", "rotating_target", "moving_target"]:
            rospy.loginfo("tiaoguopidweitiao")            
	    #self.continuous_controller.continuous_move_to_area(goal_position, point_type)
            #self.precise_approach_for_shooting(goal_position, point_type)
            #self.execute_shooting_sequence(point_type)
        else:
            # 普通点位，直接快速移动
            success = self.goto_basic(goal_position)
            return success

    def continuous_move_through_waypoints(self, waypoints, final_action=None):
        """连续经过多个路径点"""
        rospy.loginfo("🔄 开始连续移动，经过{}个路径点".format(len(waypoints)))

        # 使用连续移动控制器处理路径点
        if final_action:
            self.continuous_controller.move_through_waypoints(waypoints, final_action)

            # 如果最后是射击点，执行射击
            if final_action in ["ring_target", "rotating_target", "moving_target"]:
                final_position = waypoints[-1]
                self.precise_approach_for_shooting(final_position, final_action)
                self.execute_shooting_sequence(final_action)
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
            back_distance = 0.38
            left_distance = -0.7
            target_yaw = -90
            timeout = 80
        elif target_type == "rotating_target":
            back_distance = None
            left_distance = None
            target_yaw = -90
            timeout = 80
        elif target_type == "moving_target":
            back_distance = 1.38
            left_distance = 0.59
            target_yaw = 180
            timeout = 80
        else:
            # 终点或其他
            back_distance = 0.29
            right_distance = 0.25
            target_yaw = 180
            timeout = 100

        # 使用PID微调系统
        if target_type in ["ring_target", "rotating_target", "moving_target"]:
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
        rospy.loginfo("🎯 开始智能射击: {}".format(target_type))

        # 根据目标类型确定目标ID
        target_id_map = {
            "ring_target": 1,
            "rotating_target": 2, 
            "moving_target": 6
        }
        
        target_id = target_id_map.get(target_type, 1)
        
        # 启动射击控制器
        self.shooting_controller.start_shooting_sequence(target_id)

        # 等待射击完成
        rate = rospy.Rate(10)
        timeout_count = 0
        max_timeout = 300  # 30秒超时
        
        while not rospy.is_shutdown() and timeout_count < max_timeout:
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

    def simple_pid_approach(self, target_yaw, front_distance=None, left_distance=None,
                            right_distance=None, back_distance=None, task_type="shooting", timeout=300):
        """简化的PID微调函数"""
        
        # PID参数设置
        w_kp = 1.0
        w_ki = 0.001
        w_kd = 0.02
        
        count = 0
        time_count = 0
        rate = rospy.Rate(7)  # 7Hz控制频率
        
        rospy.loginfo("🎯 开始简化PID微调 -> [朝向: %d°, 前: %s, 左: %s, 右: %s, 后: %s]",
                      target_yaw, front_distance, left_distance, right_distance, back_distance)
        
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
            
            # 创建速度命令
            speed = Twist()
            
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
            
            # 角度控制
            p_pid = self.p_pid_cal(target_yaw, self.yaw)
            speed.angular.z = p_pid / 180.0 * 3.14159265359
            
            # 发布速度命令
            self.pub.publish(speed)
            
            # 检查精度要求
            position_ok = True
            angle_ok = True
            
            # 检查位置误差
            if front_distance is not None:
                position_ok = position_ok and abs(wich_x - front_distance) <= 0.03
            if back_distance is not None:
                position_ok = position_ok and abs(wich_x - back_distance) <= 0.03
            if left_distance is not None:
                position_ok = position_ok and abs(wich_y - left_distance) <= 0.03
            if right_distance is not None:
                position_ok = position_ok and abs(wich_y - right_distance) <= 0.03
            
            # 检查角度误差
            current_deg = (self.yaw / 3.1415926 * 180 + 180) % 360
            angle_error = abs(target_yaw - current_deg)
            if angle_error > 180:
                angle_error = 360 - angle_error
            angle_ok = angle_error <= 3
            
            # 更新稳定计数
            if position_ok and angle_ok:
                count += 1
                if count >= 3:  # 连续3次稳定就停止
                    speed.linear.x = 0
                    speed.linear.y = 0
                    speed.angular.z = 0
                    self.pub.publish(speed)
                    rospy.loginfo("✅ 简化PID微调成功完成！用时: %.2f秒", time_count / 7.0)
                    return True
            else:
                count = 0
            
            time_count += 1
            rate.sleep()
        
        # 超时处理
        rospy.logwarn("⏰ 简化PID微调超时，停止调整")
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
    
    # 设置默认目标
    navi.rotating_target = 2  # 默认旋转靶2号
    navi.moving_target = 6    # 默认移动靶6号
    rospy.loginfo("使用默认目标: 旋转靶{}号, 移动靶{}号".format(navi.rotating_target, navi.moving_target))

    rospy.loginfo("✅ 目标设置完成，开始执行连续移动射击任务")
    rospy.loginfo("🎯 目标: 旋转靶{}号点, 移动靶{}号点".format(navi.rotating_target, navi.moving_target))

    # 3. 🎯 执行连续移动射击任务流程

    # 任务1：环形标靶
    navi.time_recorder.record_event('mission1_start', '开始环形标靶任务')
    #navi.continuous_move_to_shoot_point([0.6, -0.7, 0.0], "ring_target")
    waypoints_to_rotating = [
        [0.0, 0.0, 180.0],
        #[0.6, -0.7, -90.0]
    ]
    navi.continuous_move_through_waypoints(waypoints_to_rotating, "rotating_target")
    rospy.sleep(100)
    navi.time_recorder.record_event('mission1_end', '环形标靶任务完成')
    rospy.loginfo("🎯 环形标靶任务完成，立即连续移动到下一个区域")

    # 任务2：🔄 连续移动到旋转靶区域
    navi.time_recorder.record_event('continuous_move1_start', '开始连续移动到旋转靶区域')

    waypoints_to_rotating = [
        [0.08, -0.48, 0.0],
        [0.08, -1.63, 0.0],
        [1.15, -1.63, 0.0]
    ]
    navi.continuous_move_through_waypoints(waypoints_to_rotating, "rotating_target")
    navi.time_recorder.record_event('continuous_move1_end', '连续移动到旋转靶区域完成')
    rospy.loginfo("🎯 旋转靶任务完成，立即连续移动到下一个区域")

    # 任务3：🔄 连续移动到移动靶区域
    navi.time_recorder.record_event('continuous_move2_start', '开始连续移动到移动靶区域')

    waypoints_to_moving = [
        [0.15, -1.63, 0.0],
        [0.15, -2.86, 0.0],
        [1.08, -2.80, 0.0]
    ]
    navi.continuous_move_through_waypoints(waypoints_to_moving, "moving_target")
    
    navi.time_recorder.record_event('continuous_move2_end', '连续移动到移动靶区域完成')
    rospy.loginfo("🎯 移动靶任务完成，前往终点")

    # 任务4：导航到终点
    navi.time_recorder.record_event('final_mission_start', '开始终点导航')
    navi.continuous_controller.continuous_move_to_area([0.51, -2.87, 0.0], "终点")

    rospy.loginfo("===== 🎯 所有连续移动射击任务完成，已到达终点 =====")

    total_time = time.time() - navi.time_recorder.start_time if navi.time_recorder.start_time else 0
    rospy.loginfo("⏰ 比赛总用时: {:.2f}秒 ({:.1f}分钟)".format(total_time, total_time / 60))
    # 终点精确定位
    success = navi.simple_pid_approach(180, back_distance=0.29, right_distance=0.25,
                                     task_type="end_point", timeout=100)
    if success:
        rospy.loginfo("🎯 成功到达终点并完成精确定位")
    navi.time_recorder.record_event('final_mission_end', '到达终点')
    
    # 休息1秒后播报完成
    rospy.sleep(1)
    navi.time_recorder.record_event('competition_end', '比赛完成')

    rospy.loginfo("===== 🎯 所有连续移动射击任务完成，已到达终点 =====")

    total_time = time.time() - navi.time_recorder.start_time if navi.time_recorder.start_time else 0
    rospy.loginfo("⏰ 比赛总用时: {:.2f}秒 ({:.1f}分钟)".format(total_time, total_time / 60))

    while not rospy.is_shutdown():
          r.sleep()
