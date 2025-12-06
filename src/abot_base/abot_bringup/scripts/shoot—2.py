#!/usr/bin/env python2
# -*- coding: utf-8 -*-

import rospy
import math
import time
import serial
from math import sin, cos, pi
from geometry_msgs.msg import Twist, Point
from ar_track_alvar_msgs.msg import AlvarMarkers
from sensor_msgs.msg import LaserScan
import tf
from tf import transformations

class ShootingTester:
    def __init__(self):
        rospy.init_node('shooting_tester')
        
        # 发布器
        self.pub = rospy.Publisher("/cmd_vel", Twist, queue_size=1000)
        
        # 射击控制变量
        self.flog = 0  # 0:环形靶 2:旋转靶 3:移动靶 4:完成
        self.shoot_flog = False
        self.current_mode = None
        
        # 预设目标ID（可根据需要修改）
        self.rotating_target = 1  # 旋转靶ID
        self.moving_target = 6    # 移动靶ID
        
        self.shooting_strategies = {
            'ring_target': {
                'required_frames': 6,
                'tolerance': 8,
                'max_wait_time': 15,
                'adjustment_speed': 0.010
            },
            'rotating_target': {
                'tolerance': 0.08,
                'max_wait_time': 99,
                'adjustment_speed': 1.4,
                'min_shot_interval': 1.5
            },
            'moving_target': {
                'tolerance': 0.060,
                'max_wait_time': 20,
                'adjustment_speed': 1.0
            }
        }
        
        
        # 环形标靶计数器
        self.ring_stable_count = 0
        self.last_shot_time = 0
        
        # 移动靶轨迹数据
        self.position_history = []
        self.velocity_estimate = 0.0
        
        # 射击时间记录
        self.shooting_start_time = None
        
        # 串口初始化
        try:
            self.ser = serial.Serial(port="/dev/shoot", baudrate=9600, parity="N", bytesize=8, stopbits=1)
            rospy.loginfo("[成功] 射击串口初始化成功")
        except Exception as e:
            rospy.logwarn("[警告] 射击串口初始化失败: %s", e)
            self.ser = None
        
        # 订阅器
        self.find_sub = rospy.Subscriber('/object_position', Point, self.find_cb)
        self.ar_sub = rospy.Subscriber('/ar_pose_marker', AlvarMarkers, self.ar_cb)
        self.laser_sub = rospy.Subscriber('/scan_filtered', LaserScan, self.handle_laserscan)
        
        # 激光雷达数据
        self.filtered_x_f = 0.0
        self.filtered_x_b = 0.0
        self.filtered_y_l = 0.0
        self.filtered_y_r = 0.0
        self.laser_filter_alpha = 0.3
        
        # TF监听器
        self.tf_listener = tf.TransformListener()
        
        rospy.loginfo("[射击] 射击调参程序初始化完成")
        rospy.sleep(2)  # 等待所有话题连接
    
    def show_menu(self):
        """显示选择菜单"""
        print("\n" + "="*50)
        print("[射击] 射击调参测试程序")
        print("="*50)
        print("请选择射击模式:")
        print("1 - 环形标靶射击")
        print("2 - 旋转靶射击 (目标ID: {})".format(self.rotating_target))
        print("3 - 移动靶射击 (目标ID: {})".format(self.moving_target))
        print("4 - 修改目标ID")
        print("0 - 退出程序")
        print("="*50)
    
    def modify_target_ids(self):
        """修改目标ID"""
        try:
            print("当前设置:")
            print("旋转靶ID: {}".format(self.rotating_target))
            print("移动靶ID: {}".format(self.moving_target))
            
            new_rotating = input("请输入新的旋转靶ID (1-5, 直接回车保持不变): ")
            if new_rotating:
                self.rotating_target = int(new_rotating)
                print("[成功] 旋转靶ID已修改为: {}".format(self.rotating_target))
            
            new_moving = input("请输入新的移动靶ID (6-8, 直接回车保持不变): ")
            if new_moving:
                self.moving_target = int(new_moving)
                print("[成功] 移动靶ID已修改为: {}".format(self.moving_target))
                
        except ValueError:
            print("[错误] 输入格式错误，保持原设置")
    
    def start_shooting_test(self, mode):
        """开始射击测试"""
        self.current_mode = mode
        self.shooting_start_time = time.time()
        self.last_shot_time = 0
        
        # 重置计数器
        self.ring_stable_count = 0
        self.position_history = []
        self.velocity_estimate = 0.0
        
        # 设置对应的射击模式
        if mode == 1:  # 环形标靶
            self.flog = 0
            print("[射击] 开始环形标靶射击测试...")
        elif mode == 2:  # 旋转靶
            self.flog = 2
            print("[射击] 开始旋转靶射击测试 (目标ID: {})...".format(self.rotating_target))
        elif mode == 3:  # 移动靶
            self.flog = 3
            print("[射击] 开始移动靶射击测试 (目标ID: {})...".format(self.moving_target))
        
        self.shoot_flog = True
        
        print("[检测] 等待目标检测...")
        print("[停止] 按 Ctrl+C 可中止当前射击")
        
    def stop_shooting_test(self):
        """停止射击测试"""
        self.shoot_flog = False
        self.pub.publish(Twist())  # 停止运动
        
        if self.flog == 4:
            print("[成功] 射击成功完成!")
        else:
            print("[停止] 射击测试停止")
        
        # 计算用时
        if self.shooting_start_time:
            duration = time.time() - self.shooting_start_time
            print("[时间] 射击用时: {:.2f}秒".format(duration))
        
        self.flog = 4
        print("\n按回车继续...")
        raw_input()
    
    def is_shooting_timeout(self):
        """检查是否超时"""
        if not self.shooting_start_time:
            return False
        
        strategy_key = ['ring_target', '', 'rotating_target', 'moving_target'][self.flog]
        if strategy_key and strategy_key in self.shooting_strategies:
            max_wait = self.shooting_strategies[strategy_key]['max_wait_time']
            return (time.time() - self.shooting_start_time) > max_wait
        return False
    
    def fire_shot(self):
        """发射子弹"""
        try:
            if self.ser:
                self.ser.write(b'\x55\x01\x12\x00\x00\x00\x01\x69')
                time.sleep(0.3)
                self.ser.write(b'\x55\x01\x11\x00\x00\x00\x01\x68')
                print("[射击] 射击!")
                self.flog = 4  # 标记完成
            else:
                print("[射击] 模拟射击! (串口未连接)")
                self.flog = 4
        except Exception as e:
            print("[错误] 射击失败: {}".format(e))
    
    # =================== 射击回调函数 ===================
    
    def find_cb(self, point_msg):
        """环形标靶检测回调"""
        if not self.shoot_flog or self.flog != 0:
            return
        
        strategy = self.shooting_strategies['ring_target']
        flog0 = point_msg.x - 320
        error = abs(flog0)
        
        print("[射击] 环形标靶: x={}, error={:.3f}, z={}".format(
            point_msg.x, error, point_msg.z))
        
        # 检查稳定性
        if error <= strategy['tolerance'] and point_msg.z == 126:
            self.ring_stable_count += 1
            print("[成功] 稳定帧 {}/{}, 误差={:.3f}".format(
                self.ring_stable_count, strategy['required_frames'], error))
            
            if self.ring_stable_count >= strategy['required_frames']:
                print("[射击] 满足射击条件!")
                self.fire_shot()
                return
        else:
            if self.ring_stable_count > 0:
                print("[警告] 稳定性丢失，重置计数")
            self.ring_stable_count = 0
            
            # 位置调整
            if error > strategy['tolerance']:
                msg = Twist()
                msg.angular.z = -strategy['adjustment_speed'] * flog0
                self.pub.publish(msg)
                print("[调整] 调整中: 角速度={:.6f}".format(msg.angular.z))
    
    def ar_cb(self, data):
        """AR码检测回调"""
        if not self.shoot_flog or self.flog not in [2, 3]:
            return
        
        target_markers = []
        for marker in data.markers:
            if self.flog == 2 and marker.id == self.rotating_target:  # 旋转靶
                target_markers.append(marker)
            elif self.flog == 3 and marker.id == self.moving_target:  # 移动靶
                target_markers.append(marker)
        
        if not target_markers:
            return
        
        marker = target_markers[0]  # 取第一个匹配的目标
        
        if self.flog == 2:
            self.handle_rotating_target(marker)
        elif self.flog == 3:
            self.handle_moving_target(marker)
    
    def handle_rotating_target(self, marker):
        """处理旋转靶"""
        strategy = self.shooting_strategies['rotating_target']
        ar_x = marker.pose.pose.position.x
        ar_y = marker.pose.pose.position.y
        
        # 射击区域判断 左max_y 右min_y (参考原程序)
        Min_y = -0.49
        Max_y = -0.43
        
        current_time = time.time()
        time_since_last_shot = current_time - self.last_shot_time
        shot_interval_ok = time_since_last_shot > strategy.get('min_shot_interval', 1.5)
        
        x_in_range = abs(ar_x) < strategy['tolerance']
        y_in_range = Min_y <= ar_y <= Max_y
        
        print("[射击] 旋转靶{}: X={:.3f}({}), Y={:.3f}({}), 间隔={:.1f}s({})".format(
            marker.id, ar_x, "✓" if x_in_range else "✗",
            ar_y, "✓" if y_in_range else "✗",
            time_since_last_shot, "✓" if shot_interval_ok else "✗"))
        
        if x_in_range and y_in_range and shot_interval_ok:
            print("[射击] 旋转靶射击条件满足!")
            self.fire_shot()
            self.fire_shot()
            self.last_shot_time = current_time
        else:
            # 位置调整
            if abs(ar_x) >= strategy['tolerance']:
                msg = Twist()
                msg.angular.z = -strategy['adjustment_speed'] * ar_x
                self.pub.publish(msg)
                print("[调整] 调整中: 角速度={:.6f}".format(msg.angular.z))

    def handle_moving_target(self, marker):
        """处理移动靶"""
        strategy = self.shooting_strategies['moving_target']
        ar_x = marker.pose.pose.position.x
        ar_y = marker.pose.pose.position.y
        
        # 记录位置历史
        current_time = time.time()
        self.position_history.append((current_time, ar_x))
        
        if len(self.position_history) > 10:
            self.position_history = self.position_history[-8:]
        
        # 速度估算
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
        
        # 预测位置
        prediction_delay = 0.05
        predicted_x = ar_x + self.velocity_estimate * prediction_delay
        
        should_shoot = abs(predicted_x) < strategy['tolerance']
        
        print("[射击] 移动靶{}: 当前X={:.3f}, 预测X={:.3f}, 速度={:.3f}, 射击={}".format(
            marker.id, ar_x, predicted_x, self.velocity_estimate, should_shoot))
        
        if should_shoot:
            print("[射击] 移动靶预测射击!")
            self.fire_shot()
        else:
            # 跟踪调整
            if abs(ar_x) >= strategy['tolerance']:
                msg = Twist()
                msg.angular.z = -strategy['adjustment_speed'] * ar_x
                self.pub.publish(msg)
                print("[调整] 跟踪中: 角速度={:.6f}".format(msg.angular.z))
    
    def handle_laserscan(self, scan):
        """处理激光雷达数据"""
        if len(scan.ranges) >= 720:
            # 简化的雷达数据处理
            front_ranges = scan.ranges[350:370]
            back_ranges = scan.ranges[0:20] + scan.ranges[700:720]
            left_ranges = scan.ranges[530:550]
            right_ranges = scan.ranges[170:190]
            
            # 取有效距离的平均值
            def get_valid_avg(ranges):
                valid_ranges = [r for r in ranges if r != float('inf') and r > 0.02]
                return sum(valid_ranges) / len(valid_ranges) if valid_ranges else 10.0
            
            raw_x_f = get_valid_avg(front_ranges)
            raw_x_b = get_valid_avg(back_ranges)
            raw_y_l = get_valid_avg(left_ranges)
            raw_y_r = get_valid_avg(right_ranges)
            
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
    
    def run(self):
        """主运行循环"""
        print("[射击] 射击调参程序启动成功!")
        
        while not rospy.is_shutdown():
            try:
                self.show_menu()
                choice = raw_input("请选择模式 (0-4): ").strip()
                
                if choice == '0':
                    print("程序退出")
                    break
                elif choice == '1':
                    print("按回车开始环形标靶射击测试...")
                    raw_input()
                    self.start_shooting_test(1)
                elif choice == '2':
                    print("按回车开始旋转靶射击测试...")
                    raw_input()
                    self.start_shooting_test(2)
                elif choice == '3':
                    print("按回车开始移动靶射击测试...")
                    raw_input()
                    self.start_shooting_test(3)
                elif choice == '4':
                    self.modify_target_ids()
                    continue
                else:
                    print("[错误] 无效选择，请重新输入")
                    continue
                
                # 射击循环
                if choice in ['1', '2', '3']:
                    rate = rospy.Rate(10)
                    while not rospy.is_shutdown() and self.shoot_flog:
                        if self.flog == 4 or self.is_shooting_timeout():
                            break
                        rate.sleep()
                    
                    self.stop_shooting_test()
                
            except KeyboardInterrupt:
                if self.shoot_flog:
                    print("\n[停止] 中止射击测试")
                    self.stop_shooting_test()
                else:
                    print("\n程序退出")
                    break
            except Exception as e:
                print("[错误] 发生错误: {}".format(e))
                if self.shoot_flog:
                    self.stop_shooting_test()

if __name__ == "__main__":
    try:
        tester = ShootingTester()
        tester.run()
    except rospy.ROSInterruptException:
        print("ROS中断")
    except Exception as e:
        print("程序异常: {}".format(e))
