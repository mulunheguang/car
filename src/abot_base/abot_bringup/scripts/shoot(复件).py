#!/usr/bin/env python2
# -*- coding: utf-8 -*-

import rospy
import math
import actionlib
import time
import os
import tf
import serial
from math import sin, cos, pi
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist, Point
from std_msgs.msg import String
from ar_track_alvar_msgs.msg import AlvarMarkers
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from actionlib_msgs.msg import GoalStatus
from tf import transformations
from sensor_msgs.msg import LaserScan
from shoot_xfyun_asr import ShootXfyunASR
import threading
import subprocess
import signal

# 射击全局变量和阈值
Min_y = -0.49
Max_y = -0.43


# =================== �� 连续移动控制系统 ===================
class ContinuousMoveController:

    def __init__(self, navigation_demo):
        self.navi = navigation_demo

    def continuous_move_to_area(self, target_area, area_name, switch_distance=0.5):
        rospy.loginfo("�� 开始快速移动到{}区域，目标: {}".format(area_name, target_area))

        self.send_area_goal(target_area)

        self.monitor_approach_distance(target_area, switch_distance)

        self.cancel_move_base()
        rospy.loginfo("✅ 到达{}区域附近，准备精确控制".format(area_name))

    def move_through_waypoints(self, waypoints, final_area_name):
        """连续经过路径点 - 核心效率提升功能"""
        rospy.loginfo("�� 开始连续移动，经过{}个路径点到达{}".format(len(waypoints), final_area_name))

        for i, waypoint in enumerate(waypoints):
            if i == len(waypoints) - 1:
                # 最后一个点：接近时切换控制
                rospy.loginfo("�� 到达最终区域点: {}".format(waypoint))
                self.continuous_move_to_area(waypoint, final_area_name)
            else:
                # 中间点：快速通过，不停止
                rospy.loginfo("�� 快速通过路径点{}: {}".format(i + 1, waypoint))
                self.send_area_goal(waypoint)
                self.monitor_pass_through(waypoint, pass_distance=0.15)

    def send_area_goal(self, target_area):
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
        rospy.loginfo("�� 发送move_base目标: {}".format(target_area))

    def cancel_move_base(self):
        self.navi.move_base.cancel_goal()
        rospy.loginfo("⏹️ 取消move_base，切换到精确控制")
        # 短暂停顿确保切换平稳
        rospy.sleep(0.2)

    def monitor_approach_distance(self, target, switch_distance=0.5):
        rate = rospy.Rate(10)
        while not rospy.is_shutdown():
            # 直接使用持续更新的坐标
            distance = math.sqrt(
                (self.navi.current_x - target[0]) ** 2 +
                (self.navi.current_y - target[1]) ** 2
            )

            rospy.loginfo("�� 距离目标: {:.3f}m，切换阈值: {:.3f}m".format(distance, switch_distance))

            if distance < switch_distance:
                rospy.loginfo("✅ 接近目标，距离{:.2f}m，切换控制模式".format(distance))
                break

            rate.sleep()

    def monitor_pass_through(self, waypoint, pass_distance=0.15):
        """监控通过路径点 - 接近即算通过，不停止"""
        rate = rospy.Rate(10)
        while not rospy.is_shutdown():
            # 直接使用持续更新的坐标
            distance = math.sqrt(
                (self.navi.current_x - waypoint[0]) ** 2 +
                (self.navi.current_y - waypoint[1]) ** 2
            )

            rospy.loginfo("�� 距离路径点: {:.3f}m，通过阈值: {:.3f}m".format(distance, pass_distance))

            if distance < pass_distance:
                rospy.loginfo("✅ 已通过路径点 {}，继续下一个".format(waypoint))
                break

            rate.sleep()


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
        rospy.loginfo("�� 开始{}".format(description))

    def end_phase(self, phase_name, description=""):
        """结束一个阶段的计时"""
        if self.phase_start_time:
            phase_duration = time.time() - self.phase_start_time
            rospy.loginfo("�� {} 阶段用时: {:.2f}秒".format(description, phase_duration))
            return phase_duration
        return 0


# =================== 简化版智能射击策略系统 ===================
class SmartShootingController:
    """简化的智能射击控制器"""

    def __init__(self, navigation_demo):
        self.navi = navigation_demo

        # 不同目标类型的射击策略配置
        self.shooting_strategies = {
            'ring_target': {
                'type': 'consecutive_stable',
                'required_frames': 1,
                'tolerance': 0.80,
                'max_wait_time': 5,
                'adjustment_speed': 0.05  # 增加调整速度，从0.01改为0.05
            },
            'rotating_target': {
                'type': 'window_opportunity',
                'required_frames': 1,
                'tolerance': 0.08,
                'max_wait_time': 30,
                'adjustment_speed': 1.4,
                'min_shot_interval': 1.5
            },
            'moving_target': {
                'type': 'predictive_shot',
                'required_frames': 1,
                'tolerance': 0.060,
                'max_wait_time': 20,
                'adjustment_speed': 1.0,
                'prediction_enabled': True,
                'min_shot_interval': 1.5  # 添加最小射击间隔
            }
        }

        # 射击状态变量
        self.current_target_type = None
        self.shooting_start_time = None
        self.last_shot_time = 0

        self.has_fired_first_shot = False
        self.has_fired_first_shot_moving = False  # 添加这行  # 移动靶第一次射击标记
        # 环形标靶专用计数器
        self.ring_stable_count = 0

        # 旋转靶历史数据
        self.rotation_history = []

        # 移动靶轨迹数据
        self.position_history = []
        self.velocity_estimate = 0.0

    def start_shooting_sequence(self, target_type):
        """开始射击序列"""
        self.current_target_type = target_type
        self.shooting_start_time = time.time()
        self.last_shot_time = 0

        # 重置各种计数器
        self.ring_stable_count = 0
        self.rotation_history = []
        self.position_history = []
        self.velocity_estimate = 0.0
        self.has_fired_first_shot = False
        self.has_fired_first_shot_moving = False  # 添加这行

        # 设置对应的射击标志
        if target_type == 'ring_target':
            self.navi.flog = 0
        elif target_type == 'rotating_target':
            self.navi.flog = 2
        elif target_type == 'moving_target':
            self.navi.flog = 3

        self.navi.shoot_flog = True
        rospy.loginfo("�� 开始{}射击序列".format(target_type))

    def is_shooting_timeout(self):
        """检查射击是否超时"""
        if self.shooting_start_time is None:
            return False

        strategy = self.shooting_strategies.get(self.current_target_type, {})
        max_wait = strategy.get('max_wait_time', 15)

        return (time.time() - self.shooting_start_time) > max_wait

    def is_shooting_completed(self):
        """检查射击是否完成"""
        return self.navi.flog == 4

    def stop_shooting_sequence(self):
        """停止射击序列"""
        if self.current_target_type:
            if self.navi.flog == 4:
                rospy.loginfo("✅ {}射击成功完成".format(self.current_target_type))
            else:
                if self.is_shooting_timeout():
                    rospy.logwarn("⏰ {}射击超时".format(self.current_target_type))
                    # 只有环形靶超时后自动射击，旋转靶和移动靶不自动射击
                    if self.current_target_type == 'ring_target':
                        self.navi.fire_shot()
                else:
                    rospy.logwarn("❌ {}射击失败".format(self.current_target_type))

        self.navi.shoot_flog = False
        self.navi.flog = 4
        self.current_target_type = None
        self.has_fired_first_shot = False
        self.has_fired_first_shot_moving = False  # 添加这行
        rospy.loginfo("�� 射击序列结束")

    # =================== 环形标靶策略 ===================
    def handle_ring_target_shooting(self, point_msg):
        """环形标靶 - 连续稳定策略"""
        if not self.navi.shoot_flog or self.navi.flog != 0:
            return

        if self.current_target_type != 'ring_target':
            return

        strategy = self.shooting_strategies['ring_target']

        flog0 = point_msg.x - 320
        error = abs(flog0)

        rospy.loginfo("�� [环形标靶] 目标检测: x={}, flog0={}, error={:.3f}, z={}, tolerance={:.3f}".format(
            point_msg.x, flog0, error, point_msg.z, strategy['tolerance']))

        # 检查是否在稳定范围内
        if error <= strategy['tolerance'] and point_msg.z == 126:
            self.ring_stable_count += 1
            rospy.loginfo("✅ [环形标靶] 稳定计数 {}/{}, 误差={:.3f} < 阈值={:.3f}".format(
                self.ring_stable_count, strategy['required_frames'], error, strategy['tolerance']))

            # 达到稳定要求就射击
            if self.ring_stable_count >= strategy['required_frames']:
                rospy.loginfo("�� [环形标靶] 满足射击条件！连续稳定{}帧，立即射击".format(self.ring_stable_count))
                self.navi.fire_shot()  # 第1发
                self.navi.fire_shot()  # 第2发（立即射击，无间隔）
                self.navi.flog = 4
                return
        else:
            # 重置稳定计数
            if self.ring_stable_count > 0:
                rospy.loginfo("⚠️ [环形标靶] 稳定计数重置: 误差={:.3f} > 阈值={:.3f} 或 z={}!=126".format(
                    error, strategy['tolerance'], point_msg.z))
            self.ring_stable_count = 0

            # 继续调整
            if error > strategy['tolerance']:
                msg = Twist()
                msg.angular.z = strategy['adjustment_speed'] * flog0  # 修正方向：去掉负号
                self.navi.pub.publish(msg)
                rospy.loginfo("�� [环形标靶] 位置调整: flog0={:.3f}, 角速度={:.6f}".format(
                    flog0, msg.angular.z))

    # =================== 旋转靶策略 ===================
    def handle_rotating_target_shooting(self, marker):
        """旋转靶 - 改进版：添加严格ID检查，类似移动靶逻辑"""

        # 基础检查：必须是旋转靶ID范围（1-5号）
        if not (1 <= marker.id <= 5):
            return

        if self.navi.flog != 2 or self.current_target_type != 'rotating_target':
            return

        strategy = self.shooting_strategies['rotating_target']
        ar_x = marker.pose.pose.position.x
        ar_y = marker.pose.pose.position.y
        current_time = time.time()

        # 检查射击间隔（基础间隔，避免过于频繁）
        time_since_last_shot = current_time - self.last_shot_time
        base_interval_ok = time_since_last_shot > strategy.get('min_shot_interval', 1.5)

        # 判断是否在最佳射击窗口
        x_in_range = abs(ar_x) < strategy['tolerance']
        y_in_range = Min_y <= ar_y <= Max_y
        in_shooting_window = x_in_range and y_in_range

        rospy.loginfo("🎯 [旋转靶] {}号射击检查: X={:.3f}({}) Y={:.3f}({}) 间隔={:.1f}s({})".format(
            marker.id, ar_x, "✓" if x_in_range else "✗",
            ar_y, "✓" if y_in_range else "✗",
            time_since_last_shot, "✓" if base_interval_ok else "✗"))

        # 第一组射击逻辑：满足基础条件时执行第一组射击
        if in_shooting_window and base_interval_ok and not self.has_fired_first_shot:
            rospy.loginfo("🔫 [旋转靶] 第一组射击！X:{:.3f}, Y:{:.3f}".format(ar_x, ar_y))
            self.navi.fire_shot()  # 第1发
            self.navi.fire_shot()  # 第2发（立即射击，无间隔）
            self.last_shot_time = current_time
            self.has_fired_first_shot = True  # 标记第一组射击完成
            rospy.loginfo("⌛ 等待5秒后检测射击结果...")
            rospy.sleep(5)  # 等待5秒
            # 第一组射击后直接返回，等待下次回调获取最新数据
            return

        # 第二组射击逻辑：第一组已完成，处理第二组射击
        elif self.has_fired_first_shot:
            rospy.loginfo("🔍 [调试] 进入第二组射击逻辑，当前ID={}, 期望ID={}".format(marker.id, self.navi.rotating_target))
            # 第二组射击时严格检查ID匹配
            if marker.id != self.navi.rotating_target:
                rospy.logwarn("⚠️ 第二组射击时ID不匹配，跳过第二组射击: 检测到{}号，期望{}号".format(marker.id, self.navi.rotating_target))
                self.navi.flog = 4  # 标记射击完成
                self.has_fired_first_shot = False
                return
            
            # 检查第二组射击的时间间隔
            second_shot_interval_ok = current_time - self.last_shot_time > 0.5  # 第二组射击的最小间隔
            
            # 第二组检测（使用最新marker数据 - 重新计算）
            second_shot_x_in_range = abs(ar_x) < strategy['tolerance']
            second_shot_y_in_range = Min_y <= ar_y <= Max_y
            second_in_window = second_shot_x_in_range and second_shot_y_in_range

            rospy.loginfo("🎯 [旋转靶] 第二组射击检查: X={:.3f}({}) Y={:.3f}({}) 间隔={:.1f}s({})".format(
                ar_x, "✓" if second_shot_x_in_range else "✗",
                ar_y, "✓" if second_shot_y_in_range else "✗",
                current_time - self.last_shot_time, "✓" if second_shot_interval_ok else "✗"))

            if second_in_window and second_shot_interval_ok:
                rospy.loginfo("🔫 [旋转靶] 第二组射击！X:{:.3f}, Y:{:.3f}".format(ar_x, ar_y))
                self.navi.fire_shot()  # 第3发
                self.navi.fire_shot()  # 第4发（立即射击，无间隔）
                self.last_shot_time = current_time
                self.navi.flog = 4  # 标记全部射击完成
                self.has_fired_first_shot = False  # 重置状态
            else:
                rospy.loginfo("⚠️ 第二组射击条件未满足，继续调整...")
                # 第二组射击不满足条件时，继续跟踪调整
                if abs(ar_x) >= strategy['tolerance']:
                    msg = Twist()
                    msg.angular.z = -strategy['adjustment_speed'] * ar_x
                    self.navi.pub.publish(msg)

        # 未满足第一次射击条件时，继续跟踪调整
        elif not self.has_fired_first_shot:
            if abs(ar_x) >= strategy['tolerance']:
                msg = Twist()
                msg.angular.z = -strategy['adjustment_speed'] * ar_x
                self.navi.pub.publish(msg)
    
    def check_target_exists(self, target_id):
        """检测指定ID的目标是否还存在"""
        try:
            # 获取最新的AR标记数据
            markers = rospy.wait_for_message('/ar_pose_marker', AlvarMarkers, timeout=0.5)
            
            # 检查是否包含目标ID
            for marker in markers.markers:
                if marker.id == target_id:
                    rospy.loginfo("🔍 检测到目标{}号仍存在".format(target_id))
                    return True
            
            rospy.loginfo("❌ 目标{}号已消失".format(target_id))
            return False
            
        except rospy.ROSException:
            rospy.logwarn("⚠️ 无法获取AR标记数据，假设目标仍存在")
            return True  # 保守策略：如果无法检测，假设目标仍存在

    # =================== 移动靶策略 ===================
    def handle_moving_target_shooting(self, marker):
        """移动靶 - 改进版：添加目标消失检测"""

        # 基础检查：必须是移动靶ID范围（6-8号）
        if not (6 <= marker.id <= 8):
            return

        if self.navi.flog != 3 or self.current_target_type != 'moving_target':
            return

        strategy = self.shooting_strategies['moving_target']

        ar_x = marker.pose.pose.position.x
        ar_y = marker.pose.pose.position.y

        # 记录位置历史用于速度估算
        current_time = time.time()
        self.position_history.append((current_time, ar_x))

        # 保持历史记录
        if len(self.position_history) > 10:
            self.position_history = self.position_history[-8:]

        # 简单的速度估算
        if len(self.position_history) >= 3:
            recent_positions = self.position_history[-3:]
            velocities = []
            for i in range(1, len(recent_positions)):
                dt = recent_positions[i][0] - recent_positions[i - 1][0]
                dx = recent_positions[i][1] - recent_positions[i - 1][1]
                if dt > 0:
                    velocities.append(dx / dt)

            if velocities:
                self.velocity_estimate = sum(velocities) / len(velocities)

        # 预测射击位置（简化版本）
        prediction_delay = 0.11
        predicted_x = ar_x + self.velocity_estimate * prediction_delay

        # 判断是否应该射击
        should_shoot = abs(predicted_x) < strategy['tolerance']

        # 检查射击间隔（基础间隔，避免过于频繁）
        time_since_last_shot = current_time - self.last_shot_time
        base_interval_ok = time_since_last_shot > strategy.get('min_shot_interval', 1.5)

        rospy.loginfo("�� [移动靶] {}号射击检查: 当前X={:.3f}, 预测X={:.3f}, 速度={:.3f}, 满足条件={}".format(
            marker.id, ar_x, predicted_x, self.velocity_estimate, should_shoot))

        if should_shoot:
            rospy.loginfo("�� [移动靶] {}号满足预测射击条件！立即射击".format(marker.id))
            # 第一组射击逻辑
            if not self.has_fired_first_shot_moving:
                rospy.loginfo("🔫 [移动靶] 第一组射击！X:{:.3f}, Y:{:.3f}".format(ar_x, ar_y))
                self.navi.fire_shot()  # 第1发
                self.navi.fire_shot()  # 第2发（立即射击，无间隔）
                self.last_shot_time = current_time
                self.has_fired_first_shot_moving = True
                
                # 等待1秒，让子弹飞行并击中目标
                rospy.sleep(1)
                
                # 检测目标是否还存在
                if not self.check_target_exists(self.navi.moving_target):
                    rospy.loginfo("✅ 目标已消失，可能被击中，跳过第二组射击")
                    self.navi.flog = 4
                    return
                else:
                    rospy.loginfo("⌛ 目标仍存在，准备第二组射击...")
                    rospy.sleep(1)
                    # 第一组射击后直接返回，等待下次回调获取最新数据
                    return
            # 第二组射击逻辑
            elif self.has_fired_first_shot_moving:
            	rospy.loginfo("🔍 [调试] 进入第二组射击逻辑，当前ID={}, 期望ID={}".format(marker.id, self.navi.moving_target))
                # 第二组射击时严格检查ID匹配
                if marker.id != self.navi.moving_target:
 		    rospy.logwarn("⚠️ 第二组射击时ID不匹配，跳过第二组射击: 检测到{}号，期望{}号".format(marker.id, self.navi.moving_target))
                    self.navi.flog = 4  # 标记射击完成
                    self.has_fired_first_shot_moving = False
                    rospy.logwarn("⚠️ 第二组射击时ID不匹配，跳过")
                    return
                
                second_shot_interval_ok = current_time - self.last_shot_time > 0.5
                
                # 重新计算预测位置（使用最新数据）
                predicted_x_latest = ar_x + self.velocity_estimate * 0.11
                should_shoot_latest = abs(predicted_x_latest) < strategy['tolerance']
                
                rospy.loginfo("🎯 [移动靶] 第二组射击检查: 当前X={:.3f}, 预测X={:.3f}, 间隔={:.1f}s({}), 满足条件={}".format(
                    ar_x, predicted_x_latest, current_time - self.last_shot_time, 
                    "✓" if second_shot_interval_ok else "✗", should_shoot_latest))
                
                if second_shot_interval_ok and should_shoot_latest:
                    rospy.loginfo("🔫 [移动靶] 第二组射击！X:{:.3f}, Y:{:.3f}".format(ar_x, ar_y))
                    self.navi.fire_shot()  # 第3发
                    self.navi.fire_shot()  # 第4发（立即射击，无间隔）
                    self.last_shot_time = current_time
                    self.navi.flog = 4
                    self.has_fired_first_shot_moving = False
                else:
                    rospy.loginfo("⚠️ 第二次射击条件未满足，继续调整...")
                    # 继续跟踪调整
                    if abs(ar_x) >= strategy['tolerance']:
                        msg = Twist()
                        msg.angular.z = -strategy['adjustment_speed'] * ar_x
                        self.navi.pub.publish(msg)
        else:
            # 未满足第一次射击条件时，继续跟踪调整
            if abs(ar_x) >= strategy['tolerance']:
                msg = Twist()
                msg.angular.z = -strategy['adjustment_speed'] * ar_x
                self.navi.pub.publish(msg)


# =================== �� 语音唤醒控制类 ===================
class VoiceWakeController:
    """语音唤醒控制器"""
    
    def __init__(self, navigation_demo):
        self.navi = navigation_demo
        self.wake_process = None
        self.wake_detected = False
        
    # def start_voice_wake(self):
    #     """启动语音唤醒程序"""
        rospy.loginfo("�� 启动语音唤醒系统...")
        
        try:
            # 启动语音唤醒程序（使用之前修改过的版本）
            wake_program_path = "/home/abot/yolo_ws/src/robot_yuyin/bin/ivw_record_sample"
            
            if os.path.exists(wake_program_path):
                # 清空之前的结果文件
                result_file = "/home/abot/yolo_ws/src/robot_yuyin/bin/ivw_result.txt"
                try:
                    open(result_file, 'w').close()
                except:
                    pass
                
                # 设置环境变量
                env = os.environ.copy()
                env['LD_LIBRARY_PATH'] = "/home/abot/yolo_ws/src/robot_yuyin/libs:" + env.get('LD_LIBRARY_PATH', '')
                
                # 启动语音唤醒进程，强制使用麦克风模式
                self.wake_process = subprocess.Popen(
                    [wake_program_path],
                    cwd="/home/abot/yolo_ws/src/robot_yuyin/bin/",
                    env=env,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.PIPE,
                    stdin=subprocess.PIPE,
                    universal_newlines=True,
                    bufsize=1
                )
                
                # 确保程序选择麦克风模式（发送'1'选择麦克风）
                rospy.sleep(1)  # 等待程序启动
                try:
                    self.wake_process.stdin.write('1\n')
                    self.wake_process.stdin.flush()
                    rospy.sleep(0.5)
                    # 发送'r'开始录音
                    self.wake_process.stdin.write('r\n')
                    self.wake_process.stdin.flush()
                    rospy.loginfo("�� 已发送麦克风模式选择和录音开始命令")
                except Exception as e:
                    rospy.logwarn("⚠️ 发送命令失败: {}".format(e))
                
                rospy.loginfo("✅ 语音唤醒程序启动成功")
                return True
            else:
                rospy.logerr("❌ 语音唤醒程序不存在: {}".format(wake_program_path))
                return False
                
        except Exception as e:
            rospy.logerr("❌ 启动语音唤醒失败: {}".format(e))
            return False
    
    def wait_for_wake_word(self, timeout=300):
        """等待语音唤醒"""
        rospy.loginfo("�� 等待语音唤醒词...")
        rospy.loginfo("�� 请说出唤醒词开始比赛")
        
        if not self.wake_process:
            rospy.logerr("❌ 语音唤醒程序未启动")
            return False
        
        start_time = time.time()
        
        while not rospy.is_shutdown() and (time.time() - start_time) < timeout:
            try:
                # 检查语音唤醒程序的输出
                if self.wake_process.poll() is None:  # 进程还在运行
                    # 可以通过检查输出文件或其他方式确定是否检测到唤醒词
                    # 这里简化为检查结果文件
                    if self.check_wake_result():
                        rospy.loginfo("✅ 检测到语音唤醒！")
                        self.stop_voice_wake()
                        return True
                else:
                    rospy.logwarn("⚠️ 语音唤醒程序意外退出")
                    break
                    
                time.sleep(0.1)
                
            except Exception as e:
                rospy.logerr("❌ 检查语音唤醒状态失败: {}".format(e))
                break
        
        rospy.logwarn("⏰ 语音唤醒等待超时")
        self.stop_voice_wake()
        return False
    
    def check_wake_result(self):
        """检查语音唤醒结果"""
        try:
            result_file = "/home/abot/yolo_ws/src/robot_yuyin/bin/ivw_result.txt"
            if os.path.exists(result_file):
                with open(result_file, 'r') as f:
                    content = f.read().strip()
                    if content:
                        rospy.loginfo("�� 检测到唤醒输出: {}".format(content[:200] + "..." if len(content) > 200 else content))
                        
                        # 解析JSON格式的结果，寻找关键词
                        lines = content.split('\n')
                        for line in lines:
                            if line.strip().startswith('{') and '"keyword"' in line:
                                try:
                                    import json
                                    result_data = json.loads(line.strip())
                                    if 'rlt' in result_data:
                                        for rlt in result_data['rlt']:
                                            if 'keyword' in rlt:
                                                keyword = rlt['keyword']
                                                rospy.loginfo("�� 检测到关键词: {}".format(keyword))
                                                if '比赛开始' in keyword:
                                                    rospy.loginfo("✅ 检测到语音唤醒关键词: {}".format(keyword))
                                                    # 清空结果文件为下次使用做准备
                                                    open(result_file, 'w').close()
                                                    return True
                                except json.JSONDecodeError as e:
                                    rospy.logwarn("JSON解析失败: {}".format(e))
                                    continue
                        
                        # 如果没有找到JSON格式的关键词，检查是否有其他格式的唤醒指示
                        if '比赛开始' in content:
                            rospy.loginfo("✅ 在文本中检测到唤醒关键词")
                            open(result_file, 'w').close()
                            return True
                            
            return False
        except Exception as e:
            rospy.logwarn("检查唤醒结果失败: {}".format(e))
            return False
    
    def stop_voice_wake(self):
        """停止语音唤醒程序"""
        if self.wake_process:
            try:
                # 发送停止信号
                self.wake_process.stdin.write('s\n')
                self.wake_process.stdin.flush()
                
                # 等待短时间让程序自然退出
                import time
                time.sleep(1)
                
                # 检查进程是否已经结束
                if self.wake_process.poll() is None:
                    # 进程还在运行，强制终止
                    self.wake_process.terminate()
                    time.sleep(0.5)
                    if self.wake_process.poll() is None:
                        self.wake_process.kill()
                
                rospy.loginfo("✅ 语音唤醒程序已停止")
            except Exception as e:
                # 强制终止进程
                try:
                    self.wake_process.terminate()
                    self.wake_process.kill()
                except:
                    pass
                rospy.logwarn("⚠️ 强制终止语音唤醒程序: {}".format(e))
            finally:
                self.wake_process = None


class NavigationDemo:
    def __init__(self):
        self.set_pose_pub = rospy.Publisher('/initialpose', PoseWithCovarianceStamped, queue_size=5)
        self.move_base = actionlib.SimpleActionClient("move_base", MoveBaseAction)
        self.move_base.wait_for_server(rospy.Duration(60))
        self.pub = rospy.Publisher("/cmd_vel", Twist, queue_size=1000)

        # 添加语音相关的发布器
        self.tts_pub = rospy.Publisher('/voiceWords', String, queue_size=10)

        self.asr = ShootXfyunASR(
            app_id="1cace289",
            api_key="9070ae49a736507ac7b520721d2e7fb0",
            api_secret="ZmYyMmI2ZTk3ZjI4MjZjZWQ2MmU4MDFm"
        )
        # =================== �� 语音唤醒系统 ===================
        # self.voice_wake_controller = VoiceWakeController(self)  # 注释掉语音唤醒

        # 射击任务相关变量
        self.rotating_target = None
        self.moving_target = None
        self.voice_recognized = False

        # =================== �� 连续移动控制系统 ===================
        self.continuous_controller = ContinuousMoveController(self)

        # =================== 简化版智能射击系统 ===================
        self.smart_shooter = SmartShootingController(self)

        # =================== 简化版时间记录系统 ===================
        self.time_recorder = SimpleTimeRecorder()

        # 射击状态控制
        self.flog = 0
        self.shoot_flog = False
        self.target_found = False

        # 串口初始化 (射击控制)
        try:
            self.ser = serial.Serial(port="/dev/shoot", baudrate=9600, parity="N", bytesize=8, stopbits=1)
            rospy.loginfo("✅ 射击串口初始化成功")
        except Exception as e:
            rospy.logwarn("⚠️ 射击串口初始化失败: %s", e)
            self.ser = None

        # 射击回调订阅
        self.find_sub = rospy.Subscriber('/object_position', Point, self.find_cb)
        self.ar_sub = rospy.Subscriber('/ar_pose_marker', AlvarMarkers, self.ar_cb)

        # =================== 机器人坐标信息 ===================
        self.current_x = 0.0
        self.current_y = 0.0
        self.current_z = 0.0
        self.yaw = 0.0

        # =================== PID微调系统 ===================
        self.w_kp = 0.5
        self.w_ki = 0.005
        self.w_kd = 0.006
        self.p_kp = -4
        self.p_ki = 0
        self.p_kd = -3

        # 误差记录
        self.w_e_all = 0
        self.w_last_e = 0
        self.p_e_all = 0
        self.p_last_e = 0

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
        import threading
        self.pose_thread = threading.Thread(target=self.continuous_pose_update)
        self.pose_thread.daemon = True
        self.pose_thread.start()

    # =================== �� 语音唤醒接口 ===================
    def wait_for_voice_wake(self):
        """等待语音唤醒启动"""
        rospy.loginfo("�� 准备语音唤醒系统...")
        
        # 启动语音唤醒 - 已注释
        # if self.voice_wake_controller.start_voice_wake():
        #     # 等待唤醒词
        #     if self.voice_wake_controller.wait_for_wake_word():
        #         rospy.loginfo("✅ 语音唤醒成功，开始比赛程序")
        #         return True
        #     else:
        #         rospy.logwarn("⚠️ 语音唤醒失败，切换到手动启动")
        #         return False
        # else:
        #     rospy.logwarn("⚠️ 语音唤醒系统启动失败，切换到手动启动")
        #     return False
        
        # 直接返回False，使用手动启动
        rospy.logwarn("⚠️ 语音唤醒已禁用，使用手动启动")
        return False

    def continuous_pose_update(self):
        """持续更新机器人位置 - 参考124.py的now_pose_xy函数"""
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

    # =================== �� 连续移动接口 ===================

    def continuous_move_to_shoot_point(self, goal_position, point_type="normal"):
        """连续移动到射击点"""
        rospy.loginfo("�� 连续移动导航到射击点位: {}, 类型: {}".format(goal_position, point_type))

        # 记录导航阶段开始
        if point_type != "normal":
            phase_name = "{}_nav".format(point_type)
            self.time_recorder.start_phase(phase_name, "{}导航".format(point_type))

        # 如果是射击点，使用分阶段控制
        if point_type in ["ring_target", "rotating_target", "moving_target"]:
            self.continuous_controller.continuous_move_to_area(goal_position, point_type)

            self.precise_approach_for_shooting(goal_position, point_type)

            # 记录导航阶段结束
            if point_type != "normal":
                self.time_recorder.end_phase(phase_name, "{}导航".format(point_type))
	    # 移动到瞄准射击位置后休息2秒
	    if point_type == "moving_target":
     		rospy.loginfo("⏸️ 移动靶瞄准位置休息2秒...")
    		rospy.sleep(2)

            self.execute_shooting_sequence(point_type)

        else:
            # 普通点位，直接快速移动
            success = self.goto_basic(goal_position)
            return success

    def continuous_move_through_waypoints(self, waypoints, final_action=None):
        """连续经过多个路径点"""
        rospy.loginfo("�� 开始连续移动，经过{}个路径点".format(len(waypoints)))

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
        rospy.loginfo("�� 开始射击精确接近: {} for {}".format(target_position, target_type))

        # 根据目标类型设置不同的微调参数
        if target_type == "ring_target":
            back_distance = 1.32
            left_distance = 0.58
            target_yaw = 180
            timeout = 80  # 增加射击任务超时时间
        elif target_type == "rotating_target":
            back_distance = 1.34
            left_distance = 0.57
            target_yaw = 180
            timeout = 80  # 增加射击任务超时时间
        elif target_type == "moving_target":
            back_distance = 1.38
            left_distance = 0.59
            target_yaw = 180
            timeout = 80  # 增加射击任务超时时间
        else:
            # 终点或其他
            back_distance = 0.29
            right_distance = 0.25
            target_yaw = 180
            timeout = 100  # 终点任务超时时间

        # 使用现有的PID微调系统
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

    # =================== 智能AR检测系统 ===================

    def ar_cb(self, data):
        """AR码射击回调函数"""
        if not self.shoot_flog:
            return

        # 收集所有检测到的markers
        all_markers = []
        all_ids = []

        for marker in data.markers:
            all_markers.append(marker)
            all_ids.append(marker.id)

        if not all_markers:
            return

        rospy.loginfo("�� [AR检测] 发现{}个目标: {} | 当前状态: flog={}, target_type={}".format(
            len(all_ids), sorted(all_ids), self.flog,
            getattr(self.smart_shooter, 'current_target_type', 'None')))

        # 根据flog状态进行目标筛选和处理
        if self.flog == 2:  # 旋转靶模式
            self._handle_rotating_target_detection(all_markers)
        elif self.flog == 3:  # 移动靶模式
            self._handle_moving_target_detection(all_markers)

    def _handle_rotating_target_detection(self, all_markers):
        """处理旋转靶检测"""
        rotating_markers = [m for m in all_markers if 1 <= m.id <= 5]
        rotating_ids = [m.id for m in rotating_markers]

        rospy.loginfo("�� [旋转靶筛选] 发现{}个旋转靶: {} | 期望目标: {}号".format(
            len(rotating_ids), sorted(rotating_ids), self.rotating_target))

        if not rotating_markers:
            rospy.logwarn("⚠️ [旋转靶] 未检测到任何旋转靶(1-5号)!")
            return

        # 严格匹配：只处理指定的目标ID
        target_marker = None
        for marker in rotating_markers:
            if marker.id == self.rotating_target:
                target_marker = marker
                break

        if target_marker:
            rospy.loginfo("✅ [旋转靶] 找到目标{}号，开始射击处理".format(self.rotating_target))
            self.smart_shooter.handle_rotating_target_shooting(target_marker)
        else:
            rospy.logwarn("⚠️ [旋转靶] 目标{}号不在检测范围内: {}".format(
                self.rotating_target, sorted(rotating_ids)))

    def _handle_moving_target_detection(self, all_markers):
        """处理移动靶检测"""
        moving_markers = [m for m in all_markers if 6 <= m.id <= 8]
        moving_ids = [m.id for m in moving_markers]

        rospy.loginfo("�� [移动靶筛选] 发现{}个移动靶: {} | 期望目标: {}号".format(
            len(moving_ids), sorted(moving_ids), self.moving_target))

        if not moving_markers:
            rospy.logwarn("⚠️ [移动靶] 未检测到任何移动靶(6-8号)!")
            return

        # 严格匹配：只处理指定的目标ID
        target_marker = None
        for marker in moving_markers:
            if marker.id == self.moving_target:
                target_marker = marker
                break

        if target_marker:
            rospy.loginfo("✅ [移动靶] 找到目标{}号，开始射击处理".format(self.moving_target))
            self.smart_shooter.handle_moving_target_shooting(target_marker)
        else:
            rospy.logwarn("⚠️ [移动靶] 目标{}号不在检测范围内: {}".format(
                self.moving_target, sorted(moving_ids)))

    def find_cb(self, data):
        """物体检测射击回调函数"""
        if not self.shoot_flog:
            return

        #self.smart_shooter.handle_ring_target_shooting(data)

    # =================== 智能射击系统接口 ===================

    def execute_shooting_sequence(self, target_type):
        """执行完整的射击序列"""
        rospy.loginfo("�� 开始智能射击: {}".format(target_type))

        # 记录射击阶段开始
        phase_name = "{}_shoot".format(target_type)
        self.time_recorder.start_phase(phase_name, "{}射击".format(target_type))

        # 启动智能射击控制器
        self.smart_shooter.start_shooting_sequence(target_type)

        # 等待射击完成或超时
        rate = rospy.Rate(10)
        while not rospy.is_shutdown():
            # 检查是否完成
            if self.smart_shooter.is_shooting_completed():
                rospy.loginfo("✅ {}射击完成！".format(target_type))
                break

            # 检查是否超时
            if self.smart_shooter.is_shooting_timeout():
                rospy.logwarn("⏰ {}射击超时".format(target_type))
                break

            rate.sleep()

        # 停止射击并重置状态
        self.smart_shooter.stop_shooting_sequence()

        # 确保机器人停止
        self.pub.publish(Twist())

        # 记录射击阶段结束
        self.time_recorder.end_phase(phase_name, "{}射击".format(target_type))

        # 短暂停顿确保状态稳定
        rospy.sleep(0.5)

    def fire_shot(self):
        """发射子弹"""
        try:
            if self.ser:
                self.time_recorder.record_event('shot_fired', '子弹发射')
                self.ser.write(b'\x55\x01\x12\x00\x00\x00\x01\x69')
                time.sleep(0.08)
                self.ser.write(b'\x55\x01\x11\x00\x00\x00\x01\x68')
                rospy.loginfo("�� 子弹发射！")
            else:
                rospy.logwarn("⚠️ 无法射击：串口未初始化")
        except Exception as e:
            rospy.logerr("❌ 射击失败: %s", e)

    # =================== PID微调核心函数 ===================

    def w_pid_cal(self, target, dis):
        """线性位置PID计算"""
        e = dis - target
        self.w_e_all += e
        self.w_e_all = max(min(self.w_e_all, 10), -10)
        pid = self.w_kp * e + self.w_ki * self.w_e_all + self.w_kd * (e - self.w_last_e)
        self.w_last_e = e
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
        self.p_e_all += e
        pid = self.p_kp * e + self.p_ki * self.p_e_all + self.p_kd * (e - self.p_last_e)
        self.p_last_e = e
        return pid

    def get_valid_distance(self, scan, start_index, direction, angle_resolution):
        """获取有效的雷达距离数据"""
        import math
        max_search = 60
        for i in range(max_search):
            index = (start_index + i * direction) % len(scan.ranges)
            if scan.ranges[index] != float('inf') and scan.ranges[index] > 0.02:
                distance = scan.ranges[index]
                angle = math.radians(i * angle_resolution)
                return distance * math.cos(angle)
        return 10.0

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

    def update_pose(self, event=None):
        """更新机器人姿态"""
        try:
            (trans, rot) = self.tf_listener.lookupTransform('/map', '/base_link', rospy.Time(0))

            self.current_x = trans[0]
            self.current_y = trans[1]
            self.current_z = trans[2]

            euler = tf.transformations.euler_from_quaternion(rot)
            self.yaw = euler[2]
        except:
            pass

    def simple_pid_approach(self, target_yaw, front_distance=None, left_distance=None,
                            right_distance=None, back_distance=None, task_type="shooting", timeout=300):
        """简化的PID微调函数 - 参考pid_stop2架构"""
        
        # 重置PID累积误差
        self.w_e_all = 0
        self.p_e_all = 0
        
        # PID参数设置 - 优化为更稳定的参数
        w_kp = 1.0  # 降低增益减少震荡
        w_ki = 0.001
        w_kd = 0.02  # 增加微分项抑制超调
        
        count = 0
        time_count = 0
        rate = rospy.Rate(7)  # 7Hz控制频率
        
        rospy.loginfo("�� 开始简化PID微调 -> [朝向: %d°, 前: %s, 左: %s, 右: %s, 后: %s]",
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
            
            # 检查精度要求 - 参考pid_stop2的精度标准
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
            
            # 更新稳定计数 - 进一步降低要求
            if position_ok and angle_ok:
                count += 1
                if count >= 3:  # 降低到连续3次稳定就停止
                    speed.linear.x = 0
                    speed.linear.y = 0
                    speed.angular.z = 0
                    self.pub.publish(speed)
                    rospy.loginfo("✅ 简化PID微调成功完成！用时: %.2f秒", time_count / 7.0)
                    return True
            else:
                count = 0
            
            # 添加详细调试输出 - 显示误差信息
            if time_count % 7 == 0:
                error_info = []
                if back_distance is not None:
                    error_info.append("后方目标:{:.3f} 当前:{:.3f} 误差:{:.3f}".format(
                        back_distance, wich_x, abs(wich_x - back_distance)))
                if right_distance is not None:
                    error_info.append("右侧目标:{:.3f} 当前:{:.3f} 误差:{:.3f}".format(
                        right_distance, wich_y, abs(wich_y - right_distance)))
                rospy.loginfo("�� PID调试 - {} 角度目标:{}° 当前:{:.1f}° 稳定:{}/3".format(
                    " ".join(error_info), target_yaw, current_deg, count))
            
            time_count += 1
            rate.sleep()
        
        # 超时处理
        rospy.logwarn("⏰ 简化PID微调超时，停止调整")
        self.pub.publish(Twist())
        return False

    def goto_basic(self, goal_position):
        """基础导航函数"""
        rospy.loginfo("�� 开始基础导航到目标点: [%.2f, %.2f, %.1f°]",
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

    # =================== 语音功能 ===================

    def voice_publisher(self, message):
        """发布语音播报"""
        msg = String(data=message)
        self.tts_pub.publish(msg)
        print("发布语音: {}".format(message))
        time.sleep(1.5)

    def handle_voice_start_command(self):
        """处理语音开始命令"""
        max_attempts = 3
        self.time_recorder.record_event('voice_start_begin', '开始识别开始命令')

        for attempt in range(max_attempts):
            self.voice_publisher("请说比赛开始")
            rospy.loginfo("等待语音开始命令... (尝试 {}/{})".format(attempt + 1, max_attempts))

            start_recognized = self.asr.recognize_start_command()

            if start_recognized:
                self.voice_publisher("知道了")  # 修改为"知道了"
                rospy.loginfo("✅ 语音开始命令识别成功")
                self.time_recorder.record_event('voice_start_success', '开始命令识别成功')
                return True
            else:
                rospy.logwarn("未识别到开始命令，重试...")

        # 三次失败后手动输入
        rospy.logwarn("语音识别失败，请手动输入")
        self.time_recorder.record_event('voice_start_fallback', '语音识别失败，切换手动输入')
        user_input = raw_input("请输入 '1' 开始比赛: ")
        if user_input == '1':
            self.voice_publisher("知道了")  # 修改为"知道了"
            self.time_recorder.record_event('voice_start_manual', '手动输入确认开始')
            return True
        return False

    def handle_voice_target_command(self):
        """处理语音标靶命令"""
        max_attempts = 3
        self.time_recorder.record_event('voice_target_begin', '开始识别标靶命令')

        for attempt in range(max_attempts):
	    break
            rospy.loginfo("等待语音标靶命令... (尝试 {}/{})".format(attempt + 1, max_attempts))

            rotating_target, moving_target = self.asr.recognize_target_command()

            if rotating_target is not None and moving_target is not None:
                self.rotating_target = rotating_target
                self.moving_target = moving_target

                confirm_msg = "旋转靶{}号，移动靶{}号".format(rotating_target, moving_target)
                self.voice_publisher(confirm_msg)
                rospy.loginfo("✅ 语音标靶命令识别成功: {}".format(confirm_msg))
                self.time_recorder.record_event('voice_target_success', '标靶命令识别成功: {}'.format(confirm_msg))
                return True
            else:
                rospy.logwarn("标靶识别不完整，重试...")

        # 三次失败后手动输入
        rospy.logwarn("语音识别失败，请手动输入")
        self.time_recorder.record_event('voice_target_fallback', '标靶语音识别失败，切换手动输入')
        try:
            rotating_input = raw_input("请输入旋转靶号码 (1-5): ")
            moving_input = raw_input("请输入移动靶号码 (6-8): ")
            self.rotating_target = int(rotating_input)
            self.moving_target = int(moving_input)
            
            # 基本赋值成功后，尝试其他操作
            confirm_msg = "旋转靶{}号，移动靶{}号".format(self.rotating_target, self.moving_target)
            try:
                self.voice_publisher(confirm_msg)
            except Exception as e:
                rospy.logwarn("语音播报失败: {}，但继续执行".format(e))
            
            try:
                self.time_recorder.record_event('voice_target_manual', '手动输入标靶: {}'.format(confirm_msg))
            except Exception as e:
                rospy.logwarn("时间记录失败: {}，但继续执行".format(e))
            
            rospy.loginfo("✅ 手动输入成功: {}".format(confirm_msg))
            return True
        except ValueError as e:
            rospy.logerr("输入格式错误: {}".format(e))
            return False
        except Exception as e:
            rospy.logerr("手动输入失败: {}".format(e))
            return False

    def goto(self, goal_position):
        """兼容原有接口的导航函数"""
        return self.goto_basic(goal_position)


if __name__ == "__main__":
    rospy.init_node('voice_wake_shoot_program')
    r = rospy.Rate(20)
    navi = NavigationDemo()

    # 等待所有服务就绪
    rospy.loginfo("=== �� 语音唤醒智能射击程序启动 ===")
    rospy.loginfo("等待3秒确保所有服务就绪...")
    rospy.sleep(3)

    # =================== �� 语音唤醒启动流程 ===================
    rospy.loginfo("�� 开始语音唤醒等待...")

    # 尝试语音唤醒启动
    wake_success = False
    
    if not wake_success:
        # 语音唤醒失败，回退到手动启动
        rospy.loginfo("回退到手动启动模式，按回车键开始...")
        raw_input()

    # 开始比赛计时
    navi.time_recorder.start_competition()
    rospy.loginfo("===== �� 语音唤醒射击任务开始 =====")
    navi.voice_publisher("好的比赛开始")
    rospy.sleep(4)
    # 2. 语音识别标靶命令
    if not navi.handle_voice_target_command():
        rospy.logerr("标靶命令识别失败，退出程序")
        exit(1)

    navi.time_recorder.end_phase('voice_recognition', '语音识别')

    rospy.loginfo("✅ 语音识别完成，开始执行连续移动射击任务")
    rospy.loginfo("�� 目标: 旋转靶{}号点, 移动靶{}号点".format(navi.rotating_target, navi.moving_target))

    # 3. �� 执行连续移动射击任务流程

    # 任务1：环形标靶
    navi.time_recorder.record_event('mission1_start', '开始环形标靶任务')
    navi.voice_publisher("导航到环形标靶射击点")
    navi.continuous_move_to_shoot_point([1.09, -0.48, 0.0], "ring_target")
    navi.time_recorder.record_event('mission1_end', '环形标靶任务完成')
    rospy.loginfo("�� 环形标靶任务完成，立即连续移动到下一个区域")

    # 任务2：�� 连续移动到旋转靶区域
    navi.time_recorder.record_event('continuous_move1_start', '开始连续移动到旋转靶区域')
    navi.voice_publisher("连续移动到旋转靶{}号点".format(navi.rotating_target))

    waypoints_to_rotating = [
        [0.08, -0.48, 0.0],
        [0.08, -1.63, 0.0],
        [1.15, -1.63, 0.0]
    ]
    navi.continuous_move_through_waypoints(waypoints_to_rotating, "rotating_target")
    navi.time_recorder.record_event('continuous_move1_end', '连续移动到旋转靶区域完成')
    rospy.loginfo("�� 旋转靶任务完成，立即连续移动到下一个区域")

    # 任务3：�� 连续移动到移动靶区域
    navi.time_recorder.record_event('continuous_move2_start', '开始连续移动到移动靶区域')
    navi.voice_publisher("连续移动到移动靶{}号点".format(navi.moving_target))

    waypoints_to_moving = [
        [0.15, -1.63, 0.0],
        [0.15, -2.86, 0.0],
        [1.08, -2.80, 0.0]
    ]
    navi.continuous_move_through_waypoints(waypoints_to_moving, "moving_target")
    
    navi.time_recorder.record_event('continuous_move2_end', '连续移动到移动靶区域完成')
    rospy.loginfo("�� 移动靶任务完成，前往终点")

    # 任务4：导航到终点
    navi.time_recorder.record_event('final_mission_start', '开始终点导航')
    navi.voice_publisher("任务完成，导航到终点")
    navi.continuous_controller.continuous_move_to_area([0.51, -2.87, 0.0], "终点")

    rospy.loginfo("===== �� 所有连续移动射击任务完成，已到达终点 =====")

    total_time = time.time() - navi.time_recorder.start_time if navi.time_recorder.start_time else 0
    rospy.loginfo("⏰ 比赛总用时: {:.2f}秒 ({:.1f}分钟)".format(total_time, total_time / 60))
    # 终点精确定位
    success = navi.simple_pid_approach(180, back_distance=0.29, right_distance=0.25,
                                     task_type="end_point", timeout=100)
    if success:
        rospy.loginfo("�� 成功到达终点并完成精确定位")
    navi.time_recorder.record_event('final_mission_end', '到达终点')
    
    # 休息1秒后播报完成
    rospy.sleep(1)
    navi.voice_publisher("已到达终点，所有连续移动射击任务完成")
    navi.time_recorder.record_event('competition_end', '比赛完成')

    rospy.loginfo("===== 🎯 所有连续移动射击任务完成，已到达终点 =====")

    total_time = time.time() - navi.time_recorder.start_time if navi.time_recorder.start_time else 0
    rospy.loginfo("⏰ 比赛总用时: {:.2f}秒 ({:.1f}分钟)".format(total_time, total_time / 60))

    while not rospy.is_shutdown():
        r.sleep()
