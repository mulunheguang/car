#!/usr/bin/env python2
# -*- coding: utf-8 -*-
"""
功能：订阅 /scan_filtered，计算并打印雷达前、后、左、右方向的距离（每5秒打印一次）
"""

import rospy
from sensor_msgs.msg import LaserScan
import math
import numpy as np
import time

class LidarDebugNode:
    def __init__(self):
        self.latest_scan = None
        self.last_print_time = 0
        self.print_interval = 5.0  # 5秒打印一次
        
    def callback(self, scan):
        # 保存最新的扫描数据
        self.latest_scan = scan
        
        # 检查是否需要打印
        current_time = time.time()
        if current_time - self.last_print_time >= self.print_interval:
            self.print_distances()
            self.last_print_time = current_time
    
    def print_distances(self):
        if self.latest_scan is None:
            return
            
        scan = self.latest_scan
        ranges = np.array(scan.ranges)
        a_min = scan.angle_min
        a_inc = scan.angle_increment
        n = len(ranges)

        def get_avg_distance(center_angle_deg, window_deg=10):
            """计算指定角度±window范围内的平均距离"""
            center = math.radians(center_angle_deg)
            window = math.radians(window_deg)
            idx_min = int((center - window - a_min) / a_inc)
            idx_max = int((center + window - a_min) / a_inc)
            idx_min = max(0, idx_min)
            idx_max = min(n, idx_max)
            segment = ranges[idx_min:idx_max]
            valid = segment[np.isfinite(segment)]
            if len(valid) == 0:
                return None
            return round(float(np.mean(valid)), 3)

        # 四个方向的距离（单位：米）
        front = get_avg_distance(0)
        left = get_avg_distance(90)
        back = get_avg_distance(180)
        right = get_avg_distance(-90)

        rospy.loginfo("🔹 激光雷达距离检测 - 前: {} m | 左: {} m | 后: {} m | 右: {} m".format(
            front if front is not None else "N/A",
            left if left is not None else "N/A",
            back if back is not None else "N/A",
            right if right is not None else "N/A"
        ))

def main():
    rospy.init_node('lidar_debug_node', anonymous=True)
    
    # 创建节点实例
    lidar_node = LidarDebugNode()
    
    # 订阅激光雷达数据（使用过滤后的数据，与conflect.py保持一致）
    rospy.Subscriber('/scan_filtered', LaserScan, lidar_node.callback)
    
    rospy.loginfo("🔹 lidar_debug_node 已启动，每5秒打印一次激光雷达距离信息...")
    rospy.loginfo("🔹 订阅话题: /scan_filtered")
    rospy.spin()

if __name__ == '__main__':
    main()


