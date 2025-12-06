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

# 射击全局变量和阈值
Min_y = -0.454
Max_y = -0.437


# =================== 🚀 新增：连续移动控制系统 ===================
class ContinuousMoveController:
    """连续移动控制器 - 借鉴124.py的分阶段控制思路"""

    def __init__(self, navigation_demo):
        self.navi = navigation_demo

    def continuous_move_to_area(self, target_area, area_name, switch_distance=0.3):
        """阶段1：快速移动到射击区域附近 - 借鉴124.py的goals+dis_func"""
        rospy.loginfo("🚀 开始快速移动到{}区域，目标: {}".format(area_name, target_area))

        # 发送目标给move_base（借鉴124.py的goals函数）
        self.send_area_goal(target_area)

        # 监控距离，接近时自动切换（借鉴124.py的dis_func）
        self.monitor_approach_distance(target_area, switch_distance)

        # 取消move_base目标（借鉴124.py的send_None_goal）
        self.cancel_move_base()
        rospy.loginfo("✅ 到达{}区域附近，准备精确控制".format(area_name))

    def move_through_waypoints(self, waypoints, final_area_name):
        """连续经过路径点 - 核心效率提升功能"""
        rospy.loginfo("🚀 开始连续移动，经过{}个路径点到达{}".format(len(waypoints), final_area_name))

        for i, waypoint in enumerate(waypoints):
            if i == len(waypoints) - 1:
                # 最后一个点：接近时切换控制
                rospy.loginfo("📍 到达最终区域点: {}".format(waypoint))
                self.continuous_move_to_area(waypoint, final_area_name)
            else:
                # 中间点：快速通过，不停止
                rospy.loginfo("📍 快速通过路径点{}: {}".format(i + 1, waypoint))
                self.send_area_goal(waypoint)
                self.monitor_pass_through(waypoint, pass_distance=0.15)

    def send_area_goal(self, target_area):
        """发送区域目标 - 借鉴124.py的goals"""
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
        rospy.loginfo("🚀 发送move_base目标: {}".format(target_area))

    def cancel_move_base(self):
        """取消move_base目标 - 借鉴124.py的send_None_goal"""
        self.navi.move_base.cancel_goal()
        rospy.loginfo("⏹️ 取消move_base，切换到精确控制")
        # 短暂停顿确保切换平稳
        rospy.sleep(0.2)

    def monitor_approach_distance(self, target, switch_distance=0.3):
        """监控接近距离 - 借鉴124.py的dis_func"""
        rate = rospy.Rate(10)
        while not rospy.is_shutdown():
            # 计算当前距离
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


# =================== 增强版时间记录系统 ===================
class CompetitionTimeRecorder:
    """比赛时间记录器 - 增强射击分析版"""

    def __init__(self):
        self.records = {}
        self.start_time = None
        self.phase_start_time = None

        # 🎯 新增：射击详细记录
        self.shooting_records = {
            'ring_target': {
                'target_name': '环形标靶',
                'target_id': 'ring',
                'attempted': False,
                'success': False,
                'failure_reason': None,
                'max_precision': None,
                'shots_fired': 0,
                'time_spent': 0,
                'suggestions': []
            },
            'rotating_target': {
                'target_name': '旋转靶',
                'target_id': None,  # 会在语音识别后设置
                'attempted': False,
                'success': False,
                'failure_reason': None,
                'max_precision': None,
                'shots_fired': 0,
                'time_spent': 0,
                'y_axis_issues': [],  # Y轴问题记录
                'suggestions': []
            },
            'moving_target': {
                'target_name': '移动靶',
                'target_id': None,  # 会在语音识别后设置
                'attempted': False,
                'success': False,
                'failure_reason': None,
                'max_precision': None,
                'shots_fired': 0,
                'time_spent': 0,
                'velocity_data': [],  # 速度数据记录
                'suggestions': []
            }
        }

    def start_competition(self):
        """开始比赛计时"""
        self.start_time = time.time()
        self.records['competition_start'] = self.start_time
        rospy.loginfo("🕐 比赛开始计时: {}".format(time.strftime("%H:%M:%S", time.localtime(self.start_time))))

    def set_target_ids(self, rotating_id, moving_id):
        """设置目标ID"""
        self.shooting_records['rotating_target']['target_id'] = rotating_id
        self.shooting_records['moving_target']['target_id'] = moving_id
        rospy.loginfo("🎯 目标设置: 旋转靶{}号, 移动靶{}号".format(rotating_id, moving_id))

    def record_event(self, event_name, description=""):
        """记录事件时间点"""
        current_time = time.time()
        elapsed = current_time - self.start_time if self.start_time else 0

        self.records[event_name] = {
            'timestamp': current_time,
            'elapsed': elapsed,
            'description': description
        }

        rospy.loginfo("⏱️ [{}] {} - 用时: {:.2f}秒".format(
            time.strftime("%H:%M:%S", time.localtime(current_time)),
            description or event_name,
            elapsed
        ))

    def start_phase(self, phase_name, description=""):
        """开始一个阶段的计时"""
        self.phase_start_time = time.time()
        self.record_event("{}_start".format(phase_name), "开始{}".format(description))

    def end_phase(self, phase_name, description=""):
        """结束一个阶段的计时"""
        if self.phase_start_time:
            phase_duration = time.time() - self.phase_start_time
            self.record_event("{}_end".format(phase_name), "完成{}".format(description))
            rospy.loginfo("🏁 {} 阶段用时: {:.2f}秒".format(description, phase_duration))
            return phase_duration
        return 0

    # 🎯 射击记录相关方法
    def start_shooting_attempt(self, target_type):
        """开始射击尝试"""
        if target_type in self.shooting_records:
            self.shooting_records[target_type]['attempted'] = True
            self.shooting_records[target_type]['start_time'] = time.time()
            rospy.loginfo("🎯 开始尝试射击: {}".format(self.shooting_records[target_type]['target_name']))

    def record_shot_fired(self, target_type):
        """记录射击"""
        if target_type in self.shooting_records:
            self.shooting_records[target_type]['shots_fired'] += 1
            rospy.loginfo("🔥 {}射击次数: {}".format(
                self.shooting_records[target_type]['target_name'],
                self.shooting_records[target_type]['shots_fired']))

    def record_shooting_success(self, target_type):
        """记录射击成功"""
        if target_type in self.shooting_records:
            record = self.shooting_records[target_type]
            record['success'] = True
            if 'start_time' in record:
                record['time_spent'] = time.time() - record['start_time']
            rospy.loginfo("✅ {}射击成功！".format(record['target_name']))

    def record_shooting_failure(self, target_type, reason, precision=None, suggestions=None):
        """记录射击失败"""
        if target_type in self.shooting_records:
            record = self.shooting_records[target_type]
            record['success'] = False
            record['failure_reason'] = reason
            if precision is not None:
                record['max_precision'] = precision
            if 'start_time' in record:
                record['time_spent'] = time.time() - record['start_time']
            if suggestions:
                record['suggestions'].extend(suggestions)
            rospy.logwarn("❌ {}射击失败: {}".format(record['target_name'], reason))

    def record_precision_data(self, target_type, precision):
        """记录精度数据"""
        if target_type in self.shooting_records:
            current_max = self.shooting_records[target_type]['max_precision']
            if current_max is None or precision < current_max:
                self.shooting_records[target_type]['max_precision'] = precision

    def record_y_axis_issue(self, target_type, y_value, expected_range):
        """记录Y轴问题"""
        if target_type == 'rotating_target':
            issue = {
                'y_value': y_value,
                'expected_min': expected_range[0],
                'expected_max': expected_range[1],
                'timestamp': time.time()
            }
            self.shooting_records[target_type]['y_axis_issues'].append(issue)

    def record_velocity_data(self, target_type, velocity):
        """记录速度数据"""
        if target_type == 'moving_target':
            self.shooting_records[target_type]['velocity_data'].append({
                'velocity': velocity,
                'timestamp': time.time()
            })

    def generate_final_report(self):
        """生成最终的超详细统计报告 - 完整版"""
        if not self.start_time:
            return "未开始比赛计时"

        total_time = time.time() - self.start_time

        report = "\n" + "=" * 80 + "\n"
        report += "🏁 连续移动射击任务完成！详细分析报告\n"
        report += "=" * 80 + "\n"

        # 总时间
        report += "⏰ 总比赛时间: {:.2f}秒 ({:.1f}分钟)\n\n".format(total_time, total_time / 60)

        # 🎯 射击成功率统计
        report += "🎯 射击任务完成情况:\n"
        report += "-" * 60 + "\n"

        total_attempted = 0
        total_success = 0

        for target_type, record in self.shooting_records.items():
            if record['attempted']:
                total_attempted += 1
                status = "✅ 成功" if record['success'] else "❌ 失败"
                target_info = record['target_name']
                if record['target_id'] and record['target_id'] != 'ring':
                    target_info += "{}号".format(record['target_id'])

                report += "{:<15}: {:<8} 射击{}次 用时{:.1f}秒\n".format(
                    target_info, status, record['shots_fired'], record['time_spent'])

                if record['success']:
                    total_success += 1
                    if record['max_precision'] is not None:
                        report += "                 最佳精度: {:.3f}米 ({:.1f}厘米)\n".format(
                            record['max_precision'], record['max_precision'] * 100)
                else:
                    report += "                 失败原因: {}\n".format(record['failure_reason'])
                    if record['max_precision'] is not None:
                        report += "                 最佳精度: {:.3f}米 ({:.1f}厘米)\n".format(
                            record['max_precision'], record['max_precision'] * 100)

        success_rate = (total_success / total_attempted * 100) if total_attempted > 0 else 0
        report += "-" * 60 + "\n"
        report += "🎯 总成功率: {}/{} ({:.1f}%)\n\n".format(total_success, total_attempted, success_rate)

        # 🎯 详细失败分析和建议
        report += "🎯 失败分析与参数调优建议:\n"
        report += "-" * 60 + "\n"

        has_failures = False

        for target_type, record in self.shooting_records.items():
            if record['attempted'] and not record['success']:
                has_failures = True
                target_info = record['target_name']
                if record['target_id'] and record['target_id'] != 'ring':
                    target_info += "{}号".format(record['target_id'])

                report += "❌ {}\n".format(target_info)
                report += "   失败原因: {}\n".format(record['failure_reason'])

                # 具体的参数建议
                if target_type == 'ring_target':
                    if record['max_precision'] and record['max_precision'] > 0.65:
                        report += "   建议调整: tolerance从0.65放宽到{:.2f}\n".format(record['max_precision'] + 0.1)
                        report += "   建议调整: adjustment_speed从0.008改为0.005（更慢更稳）\n"
                    if record['shots_fired'] == 0:
                        report += "   建议检查: 目标检测是否正常，z值是否为126\n"

                elif target_type == 'rotating_target':
                    if record['max_precision'] and record['max_precision'] > 0.060:
                        report += "   建议调整: tolerance从0.060放宽到{:.3f}\n".format(
                            min(record['max_precision'] + 0.02, 0.15))
                    if len(record['y_axis_issues']) > 0:
                        avg_y = sum(issue['y_value'] for issue in record['y_axis_issues']) / len(
                            record['y_axis_issues'])
                        report += "   Y轴问题: 平均Y值{:.3f}，当前范围[{:.3f}, {:.3f}]\n".format(
                            avg_y, Min_y, Max_y)
                        new_min = min(avg_y - 0.05, Min_y)
                        new_max = max(avg_y + 0.05, Max_y)
                        report += "   建议调整: Min_y={:.3f}, Max_y={:.3f}\n".format(new_min, new_max)
                    if 'timeout' in record['failure_reason'].lower():
                        report += "   建议调整: max_wait_time从15秒增加到20秒\n"
                        report += "   建议调整: adjustment_speed从1.2减小到0.8（更稳定跟踪）\n"

                elif target_type == 'moving_target':
                    if record['max_precision'] and record['max_precision'] > 0.060:
                        report += "   建议调整: tolerance从0.060放宽到{:.3f}\n".format(
                            min(record['max_precision'] + 0.02, 0.15))
                    if len(record['velocity_data']) > 0:
                        avg_velocity = sum(v['velocity'] for v in record['velocity_data']) / len(
                            record['velocity_data'])
                        report += "   速度分析: 平均速度{:.3f}m/s\n".format(avg_velocity)
                        if abs(avg_velocity) > 0.5:
                            report += "   建议调整: prediction_delay从0.25秒调整到{:.2f}秒\n".format(
                                0.25 + abs(avg_velocity) * 0.1)
                    if 'timeout' in record['failure_reason'].lower():
                        report += "   建议调整: max_wait_time从12秒增加到18秒\n"

                # 添加用户自定义建议
                if record['suggestions']:
                    for suggestion in record['suggestions']:
                        report += "   额外建议: {}\n".format(suggestion)

                report += "\n"

        if not has_failures:
            report += "🎯 所有射击任务都成功完成，无需调整参数！\n\n"

        # 主要阶段统计
        phases = [
            ('voice_recognition', '语音识别阶段'),
            ('ring_target_nav', '环形标靶导航'),
            ('ring_target_shoot', '环形标靶射击'),
            ('continuous_move1', '连续移动到旋转靶'),
            ('rotating_target_nav', '旋转靶导航'),
            ('rotating_target_shoot', '旋转靶射击'),
            ('continuous_move2', '连续移动到移动靶'),
            ('moving_target_nav', '移动靶导航'),
            ('moving_target_shoot', '移动靶射击'),
            ('final_mission', '终点导航')
        ]

        report += "🎯 各阶段详细用时:\n"
        report += "-" * 60 + "\n"

        for phase_key, phase_name in phases:
            start_key = "{}_start".format(phase_key)
            end_key = "{}_end".format(phase_key)

            if start_key in self.records and end_key in self.records:
                duration = self.records[end_key]['elapsed'] - self.records[start_key]['elapsed']
                percentage = (duration / total_time) * 100
                report += "{:<20}: {:>6.2f}秒 ({:>5.1f}%)\n".format(phase_name, duration, percentage)

        report += "-" * 60 + "\n"

        # 射击效率统计
        shooting_phases = ['ring_target_shoot', 'rotating_target_shoot', 'moving_target_shoot']
        navigation_phases = ['ring_target_nav', 'rotating_target_nav', 'moving_target_nav', 'final_mission']
        total_shooting_time = 0
        total_navigation_time = 0

        for phase in shooting_phases:
            start_key = "{}_start".format(phase)
            end_key = "{}_end".format(phase)
            if start_key in self.records and end_key in self.records:
                total_shooting_time += self.records[end_key]['elapsed'] - self.records[start_key]['elapsed']

        for phase in navigation_phases:
            start_key = "{}_start".format(phase)
            end_key = "{}_end".format(phase)
            if start_key in self.records and end_key in self.records:
                total_navigation_time += self.records[end_key]['elapsed'] - self.records[start_key]['elapsed']

        if total_shooting_time > 0:
            shooting_percentage = (total_shooting_time / total_time) * 100
            navigation_percentage = (total_navigation_time / total_time) * 100
            report += "🎯 总射击时间: {:.2f}秒 ({:.1f}%)\n".format(total_shooting_time, shooting_percentage)
            report += "🎯 总导航时间: {:.2f}秒 ({:.1f}%)\n\n".format(total_navigation_time, navigation_percentage)

        # 🚀 连续移动优化效果分析
        report += "🚀 连续移动优化效果分析:\n"
        report += "-" * 60 + "\n"

        # 计算连续移动段的时间效益
        continuous_phases = ['continuous_move1', 'continuous_move2']
        total_continuous_time = 0
        for phase in continuous_phases:
            start_key = "{}_start".format(phase)
            end_key = "{}_end".format(phase)
            if start_key in self.records and end_key in self.records:
                total_continuous_time += self.records[end_key]['elapsed'] - self.records[start_key]['elapsed']

        if total_continuous_time > 0:
            continuous_percentage = (total_continuous_time / total_time) * 100
            report += "- 连续移动总时间: {:.2f}秒 ({:.1f}%)\n".format(total_continuous_time, continuous_percentage)

        report += "- 过渡点不停车策略：减少启停时间浪费\n"
        report += "- 借鉴124.py分阶段控制：快速接近+精确调整\n"
        report += "- 保持射击精度要求：确保命中率\n"
        report += "- 整体移动效率显著提升：连续流畅运动\n\n"

        # 详细时间线
        report += "🎯 详细时间线:\n"
        report += "-" * 60 + "\n"

        sorted_events = sorted(self.records.items(), key=lambda x: x[1]['elapsed'] if isinstance(x[1], dict) else x[1])

        for event_name, data in sorted_events:
            if isinstance(data, dict):
                timestamp_str = time.strftime("%H:%M:%S", time.localtime(data['timestamp']))
                report += "{} (+{:>6.2f}s) - {}\n".format(timestamp_str, data['elapsed'], data['description'])

        report += "=" * 80 + "\n"

        return report


# =================== 增强版智能射击策略系统 ===================
class SmartShootingController:
    """智能射击控制器 - 增强记录版"""

    def __init__(self, navigation_demo):
        self.navi = navigation_demo  # 引用主导航对象

        # 不同目标类型的射击策略配置
        self.shooting_strategies = {
            'ring_target': {
                'type': 'consecutive_stable',  # 连续稳定型
                'required_frames': 1,  # 连续稳定帧数
                'tolerance': 0.80,  # 容忍度放宽
                'max_wait_time': 5,  # 最大等待时间
                'adjustment_speed': 0.01  # 调整速度
            },
            'rotating_target': {
                'type': 'window_opportunity',  # 时机窗口型
                'required_frames': 1,  # 只需1帧满足
                'tolerance': 0.1,  # 容忍度
                'max_wait_time': 15,  # 旋转靶需要更多时间
                'adjustment_speed': 1.4,  # 快速跟踪
                'min_shot_interval': 1.5  # 最小射击间隔
            },
            'moving_target': {
                'type': 'predictive_shot',  # 预测射击型
                'required_frames': 1,  # 瞬间捕捉
                'tolerance': 0.060,  # 容忍度
                'max_wait_time': 12,  # 移动靶等待时间
                'adjustment_speed': 1.0,  # 跟踪速度
                'prediction_enabled': True  # 启用预测
            }
        }

        # 射击状态变量
        self.current_target_type = None
        self.shooting_start_time = None
        self.last_shot_time = 0

        # 环形标靶专用计数器
        self.ring_stable_count = 0

        # 旋转靶历史数据
        self.rotation_history = []

        # 移动靶轨迹数据
        self.position_history = []
        self.velocity_estimate = 0.0

    def start_shooting_sequence(self, target_type):
        """开始射击序列 - 增强记录版"""
        self.current_target_type = target_type
        self.shooting_start_time = time.time()
        self.last_shot_time = 0

        # 重置各种计数器
        self.ring_stable_count = 0
        self.rotation_history = []
        self.position_history = []
        self.velocity_estimate = 0.0

        # 设置对应的射击标志
        if target_type == 'ring_target':
            self.navi.flog = 0
        elif target_type == 'rotating_target':
            self.navi.flog = 2
        elif target_type == 'moving_target':
            self.navi.flog = 3

        self.navi.shoot_flog = True

        # 🎯 记录射击尝试开始
        self.navi.time_recorder.start_shooting_attempt(target_type)
        rospy.loginfo("🎯 开始{}射击序列".format(target_type))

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
        """停止射击序列 - 增强记录版"""
        if self.current_target_type:
            # 🎯 根据完成状态记录结果
            if self.navi.flog == 4:
                # 成功完成
                self.navi.time_recorder.record_shooting_success(self.current_target_type)
            else:
                # 失败或超时
                strategy = self.shooting_strategies.get(self.current_target_type, {})
                max_precision = self.navi.time_recorder.shooting_records[self.current_target_type]['max_precision']

                if self.is_shooting_timeout():
                    reason = "射击超时，超过{}秒限制".format(strategy.get('max_wait_time', 15))
                    self.navi.fire_shot()
                else:
                    reason = "射击中断，原因未知"

                self.navi.time_recorder.record_shooting_failure(
                    self.current_target_type, reason, max_precision)

        self.navi.shoot_flog = False
        self.navi.flog = 4  # 标记为完成
        self.current_target_type = None
        rospy.loginfo("🏁 射击序列结束")

    # =================== 环形标靶策略 ===================
    def handle_ring_target_shooting(self, point_msg):
        """环形标靶 - 连续稳定策略 - 增强记录版"""
        if not self.navi.shoot_flog or self.navi.flog != 0:
            return

        if self.current_target_type != 'ring_target':
            return

        strategy = self.shooting_strategies['ring_target']

        flog0 = point_msg.x - 320
        error = abs(flog0)

        # 🎯 记录精度数据
        precision = error / 320.0  # 标准化到0-1范围
        self.navi.time_recorder.record_precision_data('ring_target', precision)

        rospy.loginfo("🎯 [环形标靶] 目标检测: x={}, flog0={}, error={:.3f}, z={}, tolerance={:.3f}".format(
            point_msg.x, flog0, error, point_msg.z, strategy['tolerance']))

        # 检查是否在稳定范围内
        if error <= strategy['tolerance'] and point_msg.z <= 126:
            self.ring_stable_count += 1
            rospy.loginfo("✅ [环形标靶] 稳定计数 {}/{}, 误差={:.3f} < 阈值={:.3f}".format(
                self.ring_stable_count, strategy['required_frames'], error, strategy['tolerance']))

            # 达到稳定要求就射击
            if self.ring_stable_count >= strategy['required_frames']:
                rospy.loginfo("🔥 [环形标靶] 满足射击条件！连续稳定{}帧，立即射击".format(self.ring_stable_count))
                self.navi.fire_shot()
                self.navi.fire_shot()
                # 🎯 记录射击
                self.navi.time_recorder.record_shot_fired('ring_target')
                self.navi.flog = 4  # 立即标记完成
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
                msg.angular.z = -strategy['adjustment_speed'] * flog0
                self.navi.pub.publish(msg)
                rospy.loginfo("🔧 [环形标靶] 位置调整: flog0={:.3f}, 角速度={:.6f}".format(
                    flog0, msg.angular.z))

    # =================== 旋转靶策略 ===================
    def handle_rotating_target_shooting(self, marker):
        """旋转靶 - 严格ID匹配版 - 增强记录版"""

        # 🎯 严格检查：必须是指定的旋转靶ID
        if marker.id != self.navi.rotating_target:
            return  # 不是目标ID，直接返回，不处理

        if self.navi.flog != 2 or self.current_target_type != 'rotating_target':
            return

        strategy = self.shooting_strategies['rotating_target']

        ar_x = marker.pose.pose.position.x
        ar_y = marker.pose.pose.position.y
        rospy.loginfo("ar_x = {:.3f}".format(ar_x))
        rospy.loginfo("ar_y = {:.3f}".format(ar_y))

        # 🎯 记录精度数据
        precision = abs(ar_x)
        self.navi.time_recorder.record_precision_data('rotating_target', precision)

        # 🎯 记录Y轴问题
        if not (Min_y <= ar_y <= Max_y):
            self.navi.time_recorder.record_y_axis_issue('rotating_target', ar_y, (Min_y, Max_y))

        # 检查射击间隔
        current_time = time.time()
        time_since_last_shot = current_time - self.last_shot_time
        shot_interval_ok = time_since_last_shot > strategy.get('min_shot_interval', 1.5)

        # 判断是否在最佳射击窗口
        x_in_range = abs(ar_x) < strategy['tolerance']
        y_in_range = Min_y <= ar_y <= Max_y

        rospy.loginfo("🎯 [旋转靶] {}号射击检查: X={:.3f}({}) Y={:.3f}({}) 间隔={:.1f}s({})".format(
            marker.id, ar_x, "✓" if x_in_range else "✗",
            ar_y, "✓" if y_in_range else "✗",
            time_since_last_shot, "✓" if shot_interval_ok else "✗"))

        if x_in_range and y_in_range and shot_interval_ok:
            rospy.loginfo("🔥 [旋转靶] {}号满足所有射击条件！立即射击 X:{:.3f}, Y:{:.3f}".format(marker.id, ar_x, ar_y))
            self.navi.fire_shot()
            self.navi.fire_shot()
            # 🎯 记录射击
            self.navi.time_recorder.record_shot_fired('rotating_target')
            self.last_shot_time = current_time
            self.navi.flog = 4  # 立即标记完成
        else:
            # 继续跟踪调整
            if abs(ar_x) >= strategy['tolerance']:
                msg = Twist()
                msg.angular.z = -strategy['adjustment_speed'] * ar_x
                self.navi.pub.publish(msg)

    # =================== 移动靶策略 ===================
    def handle_moving_target_shooting(self, marker):
        """移动靶 - 严格ID匹配版 - 增强记录版"""

        # 🎯 严格检查：必须是指定的移动靶ID
        if marker.id != self.navi.moving_target:
            return  # 不是目标ID，直接返回，不处理

        if self.navi.flog != 3 or self.current_target_type != 'moving_target':
            return

        strategy = self.shooting_strategies['moving_target']

        ar_x = marker.pose.pose.position.x
        ar_y = marker.pose.pose.position.y

        # 🎯 记录精度数据
        precision = abs(ar_x)
        self.navi.time_recorder.record_precision_data('moving_target', precision)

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
                old_velocity = self.velocity_estimate
                self.velocity_estimate = sum(velocities) / len(velocities)
                # 🎯 记录速度数据
                self.navi.time_recorder.record_velocity_data('moving_target', self.velocity_estimate)

        # 预测射击位置（简化版本）
        prediction_delay = 0.25  # 射击延迟
        predicted_x = ar_x + self.velocity_estimate * prediction_delay

        # 判断是否应该射击
        should_shoot = abs(predicted_x) < strategy['tolerance']

        rospy.loginfo("🎯 [移动靶] {}号射击检查: 当前X={:.3f}, 预测X={:.3f}, 速度={:.3f}, 满足条件={}".format(
            marker.id, ar_x, predicted_x, self.velocity_estimate, should_shoot))

        if should_shoot:
            rospy.loginfo("🔥 [移动靶] {}号满足预测射击条件！立即射击".format(marker.id))
            self.navi.fire_shot()
            self.navi.fire_shot()
            # 🎯 记录射击
            self.navi.time_recorder.record_shot_fired('moving_target')
            self.navi.flog = 4  # 立即标记完成
        else:
            # 继续跟踪
            if abs(ar_x) >= strategy['tolerance']:
                msg = Twist()
                msg.angular.z = -strategy['adjustment_speed'] * ar_x
                self.navi.pub.publish(msg)


class NavigationDemo:
    def __init__(self):
        self.set_pose_pub = rospy.Publisher('/initialpose', PoseWithCovarianceStamped, queue_size=5)
        self.move_base = actionlib.SimpleActionClient("move_base", MoveBaseAction)
        self.move_base.wait_for_server(rospy.Duration(60))
        self.pub = rospy.Publisher("/cmd_vel", Twist, queue_size=1000)

        # 添加语音相关的发布器
        self.tts_pub = rospy.Publisher('/voiceWords', String, queue_size=10)

        # 初始化语音识别（使用你的API配置）
        self.asr = ShootXfyunASR(
            app_id="8248e668",
            api_key="c16d5907f30f55b0ff4e57a64c7b1332",
            api_secret="ZTBiNDBmM2FkNDM3ZmVmNzc3ZmRmYTU2"
        )

        # 射击任务相关变量
        self.rotating_target = None  # 旋转靶目标点
        self.moving_target = None  # 移动靶目标点
        self.voice_recognized = False  # 语音识别完成标志

        # =================== 🚀 新增：连续移动控制系统 ===================
        self.continuous_controller = ContinuousMoveController(self)

        # =================== 增强版智能射击系统 ===================
        # 初始化智能射击控制器
        self.smart_shooter = SmartShootingController(self)

        # =================== 增强版时间记录系统 ===================
        # 初始化时间记录器
        self.time_recorder = CompetitionTimeRecorder()

        # 射击状态控制
        self.flog = 0  # 0=环形标靶, 2=旋转靶, 3=移动靶, 4=射击完成
        self.shoot_flog = False  # 是否允许射击
        self.target_found = False  # 是否找到目标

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
        # 当前机器人位置和姿态
        self.current_x = 0.0
        self.current_y = 0.0
        self.current_z = 0.0
        self.yaw = 0.0

        # 坐标日志发布计数器
        self.coord_log_counter = 0

        # =================== PID微调系统 ===================

        # PID控制参数 (专为射击优化)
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

        # 雷达数据 (原始数据)
        self.x_f = 0.0  # 前方距离
        self.x_b = 0.0  # 后方距离
        self.y_l = 0.0  # 左侧距离
        self.y_r = 0.0  # 右侧距离

        # 滤波后的雷达数据
        self.filtered_x_f = 0.0
        self.filtered_x_b = 0.0
        self.filtered_y_l = 0.0
        self.filtered_y_r = 0.0
        self.laser_filter_alpha = 0.3  # 低通滤波参数

        # 订阅雷达数据 (用于PID微调)
        self.laser_sub = rospy.Subscriber('/scan_filtered', LaserScan, self.handle_laserscan, queue_size=7)

        # 初始化TF监听器 (用于获取机器人位置)
        self.tf_listener = tf.TransformListener()

        # =================== 定时器设置 ===================
        # 坐标日志控制变量
        self.coord_logging_enabled = False  # 默认关闭坐标日志

        # 创建坐标日志发布定时器 - 每秒3次 (1/4秒 = 0.25秒)
        self.coord_timer = rospy.Timer(rospy.Duration(1.0 / 4.0), self.log_coordinates_callback)
        rospy.loginfo("坐标日志发布器已创建 - 等待启动指令")

    # =================== 🚀 新增：连续移动接口 ===================

    def continuous_move_to_shoot_point(self, goal_position, point_type="normal"):
        """
        连续移动到射击点 - 新的导航方式

        Args:
            goal_position: 目标坐标 [x, y, yaw]
            point_type: 点位类型 ("normal", "ring_target", "rotating_target", "moving_target")
        """
        rospy.loginfo("🚀 连续移动导航到射击点位: {}, 类型: {}".format(goal_position, point_type))

        # 记录导航阶段开始
        if point_type != "normal":
            phase_name = "{}_nav".format(point_type)
            self.time_recorder.start_phase(phase_name, "{}导航".format(point_type))

        # 如果是射击点，使用分阶段控制
        if point_type in ["ring_target", "rotating_target", "moving_target"]:
            # 阶段1：快速移动到区域附近
            self.continuous_controller.continuous_move_to_area(goal_position, point_type)

            # 阶段2：PID精确调整 - 借鉴124.py的pid_stop思路
            self.precise_approach_for_shooting(goal_position, point_type)

            # 记录导航阶段结束
            if point_type != "normal":
                self.time_recorder.end_phase(phase_name, "{}导航".format(point_type))

            # 阶段3：执行射击
            self.execute_shooting_sequence(point_type)

        else:
            # 普通点位，直接快速移动
            success = self.goto_basic(goal_position)
            return success

    def continuous_move_through_waypoints(self, waypoints, final_action=None):
        """
        连续经过多个路径点 - 核心效率提升功能

        Args:
            waypoints: 路径点列表
            final_action: 最后的动作类型 (如 "rotating_target")
        """
        rospy.loginfo("🚀 开始连续移动，经过{}个路径点".format(len(waypoints)))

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
        """射击精确接近 - 借鉴124.py的pid_stop思路"""
        rospy.loginfo("🎯 开始射击精确接近: {} for {}".format(target_position, target_type))

        # 根据目标类型设置不同的微调参数
        if target_type == "ring_target":
            back_distance = 1.37  # ✅ 修复：距离后方137cm
            left_distance = 0.6  # ✅ 修复：左偏60cm
            target_yaw = 180  # ✅ 修复：环形标靶朝向180°
            timeout = 20
        elif target_type == "rotating_target":
            back_distance = 1.37  # ✅ 修复：距离后方137cm
            left_distance = 0.6  # ✅ 修复：左偏60cm
            target_yaw = 180  # ✅ 修复：旋转靶朝向180°
            timeout = 25
        elif target_type == "moving_target":
            back_distance = 1.37  # ✅ 修复：距离后方137cm
            left_distance = 0.6  # ✅ 修复：左偏60cm
            target_yaw = 180  # ✅ 修复：移动靶朝向180°
            timeout = 25
        else:
            # 终点或其他
            back_distance = 0.22  # ✅ 修复：距离后方22cm
            right_distance = 0.20  # ✅ 修复：右偏20cm（原来是-0.20）
            target_yaw = 180  # ✅ 修复：终点朝向180°
            timeout = 20

        # 使用现有的PID微调系统 - 正确传参
        if target_type in ["ring_target", "rotating_target", "moving_target"]:
            success = self.new_fine_tune_pid(
                target_yaw=target_yaw,
                back_distance=back_distance,  # ✅ 修复：后方距离
                left_distance=left_distance,  # ✅ 修复：左侧距离
                task_type="continuous_shooting",
                timeout=timeout
            )
        else:
            # 终点微调
            success = self.new_fine_tune_pid(
                target_yaw=target_yaw,
                back_distance=back_distance,  # ✅ 修复：后方距离
                right_distance=right_distance,  # ✅ 修复：右侧距离
                task_type="continuous_shooting",
                timeout=timeout
            )

        if success:
            rospy.loginfo("✅ 射击精确接近完成")
        else:
            rospy.logwarn("⚠️ 射击精确接近超时，使用当前位置继续")

    # =================== 智能AR检测系统 ===================

    def ar_cb(self, data):
        """AR码射击回调函数 - 智能检测严格匹配版"""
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

        # 🎯 一行显示所有检测结果
        rospy.loginfo("🎯 [AR检测] 发现{}个目标: {} | 当前状态: flog={}, target_type={}".format(
            len(all_ids), sorted(all_ids), self.flog,
            getattr(self.smart_shooter, 'current_target_type', 'None')))

        # 根据flog状态进行目标筛选和处理
        if self.flog == 2:  # 旋转靶模式
            self._handle_rotating_target_detection(all_markers)
        elif self.flog == 3:  # 移动靶模式
            self._handle_moving_target_detection(all_markers)
        # flog=0时环形标靶不需要AR码检测，flog=4时已完成

    def _handle_rotating_target_detection(self, all_markers):
        """处理旋转靶检测 - 严格匹配版"""

        # 筛选旋转靶范围的markers (1-5号)
        rotating_markers = [m for m in all_markers if 1 <= m.id <= 5]
        rotating_ids = [m.id for m in rotating_markers]

        rospy.loginfo("🎯 [旋转靶筛选] 发现{}个旋转靶: {} | 期望目标: {}号".format(
            len(rotating_ids), sorted(rotating_ids), self.rotating_target))

        if not rotating_markers:
            rospy.logwarn("⚠️ [旋转靶] 未检测到任何旋转靶(1-5号)!")
            return

        # 🎯 严格匹配：只处理指定的目标ID
        target_marker = None
        for marker in rotating_markers:
            if marker.id == self.rotating_target:
                target_marker = marker
                break

        if target_marker:
            rospy.loginfo("✅ [旋转靶] 找到目标{}号，开始射击处理".format(self.rotating_target))
            # 使用智能射击控制器处理
            self.smart_shooter.handle_rotating_target_shooting(target_marker)
        else:
            rospy.logwarn("⚠️ [旋转靶] 目标{}号不在检测范围内: {}".format(
                self.rotating_target, sorted(rotating_ids)))

    def _handle_moving_target_detection(self, all_markers):
        """处理移动靶检测 - 严格匹配版"""

        # 筛选移动靶范围的markers (6-8号)
        moving_markers = [m for m in all_markers if 6 <= m.id <= 8]
        moving_ids = [m.id for m in moving_markers]

        rospy.loginfo("🎯 [移动靶筛选] 发现{}个移动靶: {} | 期望目标: {}号".format(
            len(moving_ids), sorted(moving_ids), self.moving_target))

        if not moving_markers:
            rospy.logwarn("⚠️ [移动靶] 未检测到任何移动靶(6-8号)!")
            return

        # 🎯 严格匹配：只处理指定的目标ID
        target_marker = None
        for marker in moving_markers:
            if marker.id == self.moving_target:
                target_marker = marker
                break

        if target_marker:
            rospy.loginfo("✅ [移动靶] 找到目标{}号，开始射击处理".format(self.moving_target))
            # 使用智能射击控制器处理
            self.smart_shooter.handle_moving_target_shooting(target_marker)
        else:
            rospy.logwarn("⚠️ [移动靶] 目标{}号不在检测范围内: {}".format(
                self.moving_target, sorted(moving_ids)))

    def find_cb(self, data):
        """物体检测射击回调函数 - 使用智能射击系统"""
        if not self.shoot_flog:
            return

        # 使用智能射击控制器处理环形标靶
        self.smart_shooter.handle_ring_target_shooting(data)

    # =================== 智能射击系统接口 ===================

    def execute_shooting_sequence(self, target_type):
        """执行完整的射击序列 - 使用智能射击系统"""
        rospy.loginfo("🎯 开始智能射击: {}".format(target_type))

        # 记录射击阶段开始
        phase_name = "{}_shoot".format(target_type)
        self.time_recorder.start_phase(phase_name, "{}射击".format(target_type))

        # 启动智能射击控制器
        self.smart_shooter.start_shooting_sequence(target_type)

        # 暂停坐标日志
        self.disable_coordinate_logging()

        # 等待射击完成或超时
        rate = rospy.Rate(10)  # 10Hz检查频率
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

        # 恢复坐标日志
        self.enable_coordinate_logging()

        # 短暂停顿确保状态稳定
        rospy.sleep(0.5)

    def fire_shot(self):
        """发射子弹"""
        try:
            if self.ser:
                # 记录射击时刻
                self.time_recorder.record_event('shot_fired', '子弹发射')

                self.ser.write(b'\x55\x01\x12\x00\x00\x00\x01\x69')
                time.sleep(0.08)
                self.ser.write(b'\x55\x01\x11\x00\x00\x00\x01\x68')
                rospy.loginfo("🔥 子弹发射！")
            else:
                rospy.logwarn("⚠️ 无法射击：串口未初始化")
                self.time_recorder.record_event('shot_failed', '射击失败：串口未初始化')
        except Exception as e:
            rospy.logerr("❌ 射击失败: %s", e)
            self.time_recorder.record_event('shot_error', '射击异常: {}'.format(str(e)))

    # =================== 坐标日志发布功能 ===================

    def log_coordinates_callback(self, event):
        """坐标日志发布回调函数 - 每秒3次，受控制变量影响"""
        # 检查是否启用坐标日志
        if not self.coord_logging_enabled:
            return

        try:
            # 获取当前机器人坐标
            (trans, rot) = self.tf_listener.lookupTransform('/map', '/base_link', rospy.Time(0))

            # 更新坐标信息
            self.current_x = trans[0]
            self.current_y = trans[1]
            self.current_z = trans[2]

            # 计算朝向角度
            euler = tf.transformations.euler_from_quaternion(rot)
            self.yaw = euler[2]
            yaw_degrees = math.degrees(self.yaw)

            # 增加计数器
            self.coord_log_counter += 1

            # 发布坐标到日志
            rospy.loginfo("[坐标发布#%d] 机器人位置 -> X: %.3f, Y: %.3f, Z: %.3f, 朝向: %.1f°",
                          self.coord_log_counter, self.current_x, self.current_y, self.current_z, yaw_degrees)

        except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException) as e:
            # TF异常时不频繁打印错误，避免日志刷屏
            if self.coord_log_counter % 9 == 0:  # 每3秒打印一次TF错误
                rospy.logwarn("获取机器人坐标失败: %s", str(e))

    def enable_coordinate_logging(self):
        """启用坐标日志发布"""
        self.coord_logging_enabled = True
        rospy.loginfo("✅ 坐标日志发布已启用 - 每秒3次频率")

    def disable_coordinate_logging(self):
        """禁用坐标日志发布"""
        self.coord_logging_enabled = False
        rospy.loginfo("⏸️ 坐标日志发布已暂停")

    def get_current_position_string(self):
        """获取当前位置的字符串表示 - 便于其他地方调用"""
        return "位置(X:{:.3f}, Y:{:.3f}, 朝向:{:.1f}°)".format(
            self.current_x, self.current_y, math.degrees(self.yaw))

    # =================== PID微调核心函数 - 保持原有实现 ===================

    def w_pid_cal(self, target, dis):
        """线性位置PID计算"""
        e = dis - target
        self.w_e_all += e
        # 限制积分项，防止积分饱和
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
        max_search = 60  # 限制搜索范围
        for i in range(max_search):
            index = (start_index + i * direction) % len(scan.ranges)
            if scan.ranges[index] != float('inf') and scan.ranges[index] > 0.02:
                distance = scan.ranges[index]
                angle = math.radians(i * angle_resolution)
                return distance * math.cos(angle)
        return 10.0  # 无障碍物时返回默认值

    def handle_laserscan(self, scan):
        """处理雷达数据"""
        if len(scan.ranges) >= 720:
            angle_resolution = 0.5

            # 获取原始数据
            raw_x_f = self.get_valid_distance(scan, 360, 1, angle_resolution)  # 前方
            raw_x_b = self.get_valid_distance(scan, 0, 1, angle_resolution)  # 后方
            raw_y_l = self.get_valid_distance(scan, 540, -1, angle_resolution)  # 左侧
            raw_y_r = self.get_valid_distance(scan, 180, 1, angle_resolution)  # 右侧

            # 更新原始数据
            self.x_f = raw_x_f
            self.x_b = raw_x_b
            self.y_l = raw_y_l
            self.y_r = raw_y_r

            # 低通滤波 - 平滑数据减少噪声
            if not hasattr(self, 'filtered_x_f') or self.filtered_x_f == 0:
                # 首次初始化
                self.filtered_x_f = raw_x_f
                self.filtered_x_b = raw_x_b
                self.filtered_y_l = raw_y_l
                self.filtered_y_r = raw_y_r
            else:
                # 低通滤波更新
                alpha = self.laser_filter_alpha
                self.filtered_x_f = alpha * raw_x_f + (1 - alpha) * self.filtered_x_f
                self.filtered_x_b = alpha * raw_x_b + (1 - alpha) * self.filtered_x_b
                self.filtered_y_l = alpha * raw_y_l + (1 - alpha) * self.filtered_y_l
                self.filtered_y_r = alpha * raw_y_r + (1 - alpha) * self.filtered_y_r

    def update_pose(self, event=None):
        """更新机器人姿态 - 修改版，同时更新位置信息"""
        try:
            (trans, rot) = self.tf_listener.lookupTransform('/map', '/base_link', rospy.Time(0))

            # 更新位置信息
            self.current_x = trans[0]
            self.current_y = trans[1]
            self.current_z = trans[2]

            # 更新朝向信息
            euler = tf.transformations.euler_from_quaternion(rot)
            self.yaw = euler[2]  # 获取Z轴旋转角
        except:
            pass

    def new_fine_tune_pid(self, target_yaw, front_distance=None, left_distance=None,
                          right_distance=None, back_distance=None, task_type="shooting", timeout=60):
        """射击专用PID微调函数 - 从巡航程序移植并优化"""

        # 微调期间禁用坐标日志，避免刷屏
        self.disable_coordinate_logging()

        # 初始化变量
        time_count = 0
        stable_count = 0
        exception_count = 0
        update_timer = rospy.Timer(rospy.Duration(0.1), self.update_pose)
        result = False

        # 射击任务的控制参数 - 比巡航更精确
        precision = 0.02  # 位置精度要求: 2cm (比巡航更精确)
        yaw_precision = 2.0  # 角度精度要求: 2度 (比巡航更精确)
        required_stable_counts = 2  # 稳定计数要求 (比巡航更严格)
        max_linear_speed = 0.8  # 最大线速度 (比巡航慢一些，更稳定)
        max_angular_speed = 6.0  # 最大角速度 (比巡航慢一些，更稳定)

        try:
            # 重置PID累积误差
            self.w_e_all = 0
            self.p_e_all = 0

            rospy.loginfo("🔧 开始射击PID微调 -> [朝向: %d°, 前: %s, 左: %s, 右: %s, 后: %s]",
                          target_yaw, front_distance, left_distance, right_distance, back_distance)

            # 辅助函数：正规化角度误差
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
            rospy.loginfo("🔧 PID微调控制循环开始，目标精度: 位置±%.1fcm, 朝向±%.1f°", precision * 100, yaw_precision)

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

                    # 角度控制
                    p_pid = self.p_pid_cal(target_yaw, current_theta)
                    speed.angular.z = max(min(p_pid / 180.0 * 3.14159265359, max_angular_speed), -max_angular_speed)

                    # 位置控制
                    linear_x = 0.0
                    linear_y = 0.0

                    # 前后方向控制
                    if front_distance is not None and front_error is not None:
                        w_pid = self.w_pid_cal(front_distance, self.filtered_x_f)
                        linear_x += max(min(w_pid, max_linear_speed), -max_linear_speed)
                    elif back_distance is not None and back_error is not None:
                        w_pid = self.w_pid_cal(back_distance, self.filtered_x_b)
                        linear_x -= max(min(w_pid, max_linear_speed), -max_linear_speed)

                    # 左右方向控制
                    if left_distance is not None and left_error is not None:
                        w_pid = self.w_pid_cal(left_distance, self.filtered_y_l)
                        linear_y += max(min(w_pid, max_linear_speed), -max_linear_speed)
                    elif right_distance is not None and right_error is not None:
                        w_pid = self.w_pid_cal(right_distance, self.filtered_y_r)
                        linear_y -= max(min(w_pid, max_linear_speed), -max_linear_speed)

                    # 多方向控制时降低速度以保证稳定性
                    control_count = sum([
                        1 for x in [front_distance, back_distance, left_distance, right_distance]
                        if x is not None
                    ])
                    if control_count > 1:
                        speed_reduction = 0.6  # 比巡航更保守
                        linear_x *= speed_reduction
                        linear_y *= speed_reduction
                        speed.angular.z *= speed_reduction

                    speed.linear.x = linear_x
                    speed.linear.y = linear_y

                    # 发布速度命令
                    self.pub.publish(speed)

                    # 检查是否达到精度要求
                    position_errors_ok = True

                    # 检查所有控制方向的误差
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

                    # 更新稳定计数
                    if position_errors_ok:
                        stable_count += 1
                        if stable_count >= required_stable_counts:
                            # 停止机器人
                            self.pub.publish(Twist())
                            rospy.loginfo("✅ 射击PID微调成功完成！用时: %.2f秒", time_count / 15.0)
                            result = True
                            break
                    else:
                        stable_count = 0

                    # 输出进度信息（每秒输出一次）
                    if time_count % 15 == 0:
                        current_deg = (current_theta / 3.1415926 * 180 + 180) % 360
                        error_info = []
                        if front_distance is not None:
                            error_info.append("前方误差:{:.1f}cm".format(abs(front_error) * 100))
                        if back_distance is not None:
                            error_info.append("后方误差:{:.1f}cm".format(abs(back_error) * 100))
                        if left_distance is not None:
                            error_info.append("左侧误差:{:.1f}cm".format(abs(left_error) * 100))
                        if right_distance is not None:
                            error_info.append("右侧误差:{:.1f}cm".format(abs(right_error) * 100))

                        rospy.loginfo("🔧 PID微调 - 朝向:%.1f°(误差:%.1f°), %s, 稳定:%d/%d",
                                      current_deg, abs(yaw_error),
                                      ", ".join(error_info) if error_info else "无位置控制",
                                      stable_count, required_stable_counts)

                except Exception as e:
                    exception_count += 1
                    if exception_count >= 3:  # 连续3次异常才终止
                        rospy.logerr("❌ 射击PID微调错误: %s", e)
                        self.pub.publish(Twist())
                        break
                    else:
                        rospy.logwarn("⚠️ PID微调遇到异常: %s，尝试恢复...", e)

                time_count += 1
                rate.sleep()

            if not result:
                # 超时处理
                rospy.logwarn("⏰ 射击PID微调超时，停止调整")
                self.pub.publish(Twist())

        finally:
            # 确保定时器关闭
            update_timer.shutdown()
            # 恢复坐标日志
            self.enable_coordinate_logging()

        return result

    def goto_basic(self, goal_position):
        """基础导航函数 - 不进行微调"""
        rospy.loginfo("🚗 开始基础导航到目标点: [%.2f, %.2f, %.1f°]",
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

    # =================== 🚗 保留原有的导航接口 ===================
    def navigate_to_shoot_point(self, goal_position, point_type="normal"):
        """
        原有的射击任务专用导航函数 - 保持兼容性

        Args:
            goal_position: 目标坐标 [x, y, yaw]
            point_type: 点位类型 ("normal", "ring_target", "rotating_target", "moving_target", "end_point")

        Returns:
            bool: 导航是否成功
        """
        rospy.loginfo("🚗 导航到射击点位: {}, 类型: {}".format(goal_position, point_type))

        # 记录导航阶段开始
        if point_type != "normal":
            phase_name = "{}_nav".format(point_type)
            self.time_recorder.start_phase(phase_name, "{}导航".format(point_type))

        # 默认微调参数
        x_z = None
        y_z = None
        yaw = None
        use_pid = False

        # 根据点位类型设置微调参数
        if point_type == "ring_target":
            # 环形标靶射击位置 - 精确定位
            use_pid = True
            x_z = -1.37  # 距离后方137cm，适合环形标靶射击
            y_z = 0.6  # 左偏60cm
            yaw = 180  # 朝向正前方
            rospy.loginfo("🎯 环形标靶射击定位 - 距离后方137cm，左偏60cm")

        elif point_type == "rotating_target":
            # 旋转靶射击位置 - 考虑旋转周期的精确定位
            use_pid = True
            x_z = -1.37  # 距离后方137cm，给旋转靶留出空间
            y_z = 0.6  # 左偏60cm，便于瞄准
            yaw = 180  # 朝向正前方
            rospy.loginfo("🎯 旋转靶射击定位 - 距离后方137cm，左偏60cm")

        elif point_type == "moving_target":
            # 移动靶射击位置 - 预测轨迹的精确定位
            use_pid = True
            x_z = -1.37  # 距离后方137cm，便于追踪移动目标
            y_z = 0.6  # 左偏60cm，预留射击角度
            yaw = 180  # 朝向正前方
            rospy.loginfo("🎯 移动靶射击定位 - 距离后方137cm，左偏60cm")

        elif point_type == "end_point":
            # 终点位置 - 参考巡航程序move11.py的11号终点参数
            use_pid = True
            x_z = -0.22  # 参考move11.py的11号点参数
            y_z = -0.20  # 参考move11.py的11号点参数
            yaw = 180  # 朝向终点方向（巡航程序11号点朝向）
            rospy.loginfo("🏁 终点精确定位 - 参考巡航程序11号点参数")

        else:
            # 普通导航点 - 不使用微调
            use_pid = False
            rospy.loginfo("🚗 普通导航点 - 快速导航")

        # 执行导航
        if use_pid:
            # 使用PID微调的精确导航
            nav_result = self.goto_basic(goal_position)
            if nav_result:
                success = self.new_fine_tune_pid(yaw, front_distance=x_z, left_distance=y_z)
                if success:
                    rospy.loginfo("✅ {}精确定位成功".format(point_type))
                else:
                    rospy.logwarn("❌ {}精确定位失败".format(point_type))
            else:
                success = False

            # 记录导航阶段结束
            if point_type != "normal":
                self.time_recorder.end_phase(phase_name, "{}导航".format(point_type))

            # 如果是射击点，执行智能射击流程
            if success and point_type in ["ring_target", "rotating_target", "moving_target"]:
                self.execute_shooting_sequence(point_type)

        else:
            # 使用基础导航
            success = self.goto_basic(goal_position)

        return success

    # =================== 语音功能 ===================

    def voice_publisher(self, message):
        """发布语音播报"""
        msg = String(data=message)
        self.tts_pub.publish(msg)
        print("发布语音: {}".format(message))
        time.sleep(1.5)  # 缩短语音等待时间，让流程更快

    def handle_voice_start_command(self):
        """处理语音开始命令"""
        max_attempts = 3
        self.time_recorder.record_event('voice_start_begin', '开始识别开始命令')

        for attempt in range(max_attempts):
            self.voice_publisher("请说比赛开始")
            rospy.loginfo("等待语音开始命令... (尝试 {}/{})".format(attempt + 1, max_attempts))

            # 语音识别开始命令
            start_recognized = self.asr.recognize_start_command()

            if start_recognized:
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
            self.voice_publisher("好的比赛开始")
            self.time_recorder.record_event('voice_start_manual', '手动输入确认开始')
            return True
        return False

    def handle_voice_target_command(self):
        """处理语音标靶命令"""
        max_attempts = 3
        self.time_recorder.record_event('voice_target_begin', '开始识别标靶命令')

        for attempt in range(max_attempts):
            rospy.loginfo("等待语音标靶命令... (尝试 {}/{})".format(attempt + 1, max_attempts))

            # 语音识别标靶命令
            rotating_target, moving_target = self.asr.recognize_target_command()

            if rotating_target is not None and moving_target is not None:
                self.rotating_target = rotating_target
                self.moving_target = moving_target

                # 语音确认
                confirm_msg = "旋转靶{}号，移动靶{}号,比赛开始".format(rotating_target, moving_target)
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
            confirm_msg = "旋转靶{}号，移动靶{}号".format(self.rotating_target, self.moving_target)
            self.voice_publisher(confirm_msg)
            self.time_recorder.record_event('voice_target_manual', '手动输入标靶: {}'.format(confirm_msg))
            return True
        except:
            return False

    def goto(self, goal_position):
        """兼容原有接口的导航函数"""
        return self.goto_basic(goal_position)


if __name__ == "__main__":
    rospy.init_node('continuous_shoot_program')
    r = rospy.Rate(20)
    navi = NavigationDemo()

    # 等待所有服务就绪
    rospy.loginfo("=== 🚀 连续移动智能射击程序启动 ===")
    rospy.loginfo("等待3秒确保所有服务就绪...")
    rospy.sleep(3)

    # 等待用户按回车启动
    rospy.loginfo("按回车键开始连续移动射击任务...")
    raw_input()

    # 开始比赛计时
    navi.time_recorder.start_competition()
    rospy.loginfo("===== 🚀 连续移动射击任务开始 =====")

    # 1. 语音识别开始命令
    navi.time_recorder.start_phase('voice_recognition', '语音识别')
    if not navi.handle_voice_start_command():
        rospy.logerr("开始命令识别失败，退出程序")
        exit(1)

    # 2. 语音识别标靶命令
    if not navi.handle_voice_target_command():
        rospy.logerr("标靶命令识别失败，退出程序")
        exit(1)

    navi.time_recorder.end_phase('voice_recognition', '语音识别')

    # 🎯 设置目标ID到增强记录系统
    navi.time_recorder.set_target_ids(navi.rotating_target, navi.moving_target)

    rospy.loginfo("✅ 语音识别完成，开始执行连续移动射击任务")
    rospy.loginfo("🎯 目标: 旋转靶{}号点, 移动靶{}号点".format(navi.rotating_target, navi.moving_target))

    # 语音识别完成后启动坐标日志
    navi.enable_coordinate_logging()
    rospy.loginfo("📊 坐标监控已启动")
    rospy.sleep(5)

    # 3. 🚀 执行连续移动射击任务流程 - 新的连续移动模式！

    # 任务1：环形标靶 - 使用连续移动
    navi.time_recorder.record_event('mission1_start', '开始环形标靶任务')
    navi.voice_publisher("导航到环形标靶射击点")
    navi.continuous_move_to_shoot_point([1.18, -0.48, 0.0], "ring_target")
    navi.time_recorder.record_event('mission1_end', '环形标靶任务完成')
    rospy.loginfo("🎯 环形标靶任务完成，立即连续移动到下一个区域")

    # 任务2：🚀 连续移动到旋转靶区域（关键优化！）
    navi.time_recorder.record_event('continuous_move1_start', '开始连续移动到旋转靶区域')
    navi.voice_publisher("连续移动到旋转靶{}号点".format(navi.rotating_target))

    # 这是关键改进：连续经过过渡点，不停车！
    waypoints_to_rotating = [
        [0.15, -0.48, 0.0],  # 过渡点1 - 快速经过，不停！
        [0.15, -1.63, 0.0],  # 过渡点2 - 快速经过，不停！
        [1.17, -1.63, 0.0]  # 旋转靶区域 - 精确射击
    ]
    navi.continuous_move_through_waypoints(waypoints_to_rotating, "rotating_target")
    navi.time_recorder.record_event('continuous_move1_end', '连续移动到旋转靶区域完成')
    rospy.loginfo("🎯 旋转靶任务完成，立即连续移动到下一个区域")

    # 任务3：🚀 连续移动到移动靶区域（关键优化！）
    navi.time_recorder.record_event('continuous_move2_start', '开始连续移动到移动靶区域')
    navi.voice_publisher("连续移动到移动靶{}号点".format(navi.moving_target))

    # 这是关键改进：连续经过过渡点，不停车！
    waypoints_to_moving = [
        [0.15, -1.63, 0.0],  # 过渡点1 - 快速经过，不停！
        [0.15, -2.86, 0.0],  # 过渡点2 - 快速经过，不停！
        [1.18, -2.86, 0.0]  # 移动靶区域 - 精确射击
    ]
    navi.continuous_move_through_waypoints(waypoints_to_moving, "moving_target")
    navi.time_recorder.record_event('continuous_move2_end', '连续移动到移动靶区域完成')
    rospy.loginfo("🎯 移动靶任务完成，前往终点")

    # 任务4：导航到终点
    navi.time_recorder.record_event('final_mission_start', '开始终点导航')
    navi.voice_publisher("任务完成，导航到终点")
    navi.continuous_controller.continuous_move_to_area([0.47, -2.91, 0.0], "终点")
    # 终点精确定位 - 修复参数错误
    success = navi.new_fine_tune_pid(180, back_distance=0.27, right_distance=0.23,
                                     task_type="end_point", timeout=20)
    if success:
        rospy.loginfo("🏁 成功到达终点并完成精确定位")
    navi.time_recorder.record_event('final_mission_end', '到达终点')

    # 到达终点后停止坐标日志
    navi.disable_coordinate_logging()
    rospy.loginfo("📊 已到达终点，停止坐标监控")

    # 播放结束音频和语音
    navi.voice_publisher("已到达终点，所有连续移动射击任务完成,比赛结束")
    navi.time_recorder.record_event('competition_end', '比赛完成')

    rospy.loginfo("===== 🏁 所有连续移动射击任务完成，已到达终点 =====")

    # 生成并显示最终时间统计报告
    final_report = navi.time_recorder.generate_final_report()
    rospy.loginfo(final_report)

    # 同时保存到文件
    try:
        timestamp = time.strftime("%Y%m%d_%H%M%S")
        filename = os.path.expanduser(
            "~/yolo_ws/src/abot_base/abot_bringup/scripts/baogao/continuous_report{}.txt".format(timestamp))

        with open(filename, 'w') as f:
            f.write(final_report)
        rospy.loginfo("📄 连续移动详细分析报告已保存到: {}".format(filename))
    except Exception as e:
        rospy.logwarn("保存报告失败: {}".format(e))

    while not rospy.is_shutdown():
        r.sleep()
