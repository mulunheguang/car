#!/usr/bin/env python3.8
# -*- coding: utf-8 -*-
import rospy
from std_msgs.msg import String, Int32

# ======================
# 全局配置区（可扩展）
# ======================

# 全局状态变量
NAV_END = None  # 存储检测到的导航终点编号
OPERATOR = None  # 存储检测到的运算符

# 语音关键词映射表（可扩展）
KEYWORDS = {
    "一": 11,   # 关键词到导航点编号的映射
    "二": 12,
    "三": 13,
}

# 运算符映射表（可扩展）
OPERATORS = {
    "加法": "+",  # 中文运算符到符号的映射
    "减法": "-",
    "乘法": "*",
    "除法": "/",
}

# ======================
# ROS通信模块
# ======================

def chinese_callback(msg):
    """
    中文指令处理回调函数
    功能：
    1. 解析语音识别结果
    2. 识别导航终点和运算符
    3. 发布对应消息
    """
    global NAV_END, OPERATOR
    
    processed = False
    operator_found = False
    
    # 关键词检测模块
    for keyword, value in KEYWORDS.items():
        if keyword in msg.data:
            NAV_END = value
            rospy.loginfo(f"[识别成功] 导航终点 → {keyword} → 编号{NAV_END}")
            
            try:
                # 发布语音反馈
                feedback = f"终点为十{keyword}"
                arrive_pub.publish(feedback)
                
                # 发布导航终点
                nav_end_pub.publish(NAV_END)
                processed = True
            except Exception as e:
                rospy.logerr(f"[发布失败] 导航点 {NAV_END} 发布异常: {str(e)}")
            break
    
    # 运算符检测模块
    for name, symbol in OPERATORS.items():
        if name in msg.data:
            OPERATOR = symbol
            rospy.loginfo(f"[识别成功] 运算符 → {name} → {OPERATOR}")
            
            try:
                # 发布语音反馈
                feedback = f"运算符为{name}"
                arrive_pub.publish(feedback)
                
                # 发布运算符
                operator_pub.publish(OPERATOR)
                operator_found = True
            except Exception as e:
                rospy.logerr(f"[发布失败] 运算符 {OPERATOR} 发布异常: {str(e)}")
            break
    
    # 未识别处理
    if not processed and not operator_found:
        warning_msg = f"[识别警告] 未识别有效指令: {msg.data}"
        rospy.logwarn(warning_msg)
        arrive_pub.publish("指令无法识别，请重新说明")

# ======================
# 主程序模块
# ======================

def chinese_subscriber():
    """
    节点初始化函数
    功能：
    1. 初始化ROS节点
    2. 创建发布者/订阅者
    3. 启动消息循环
    """
    global nav_end_pub, operator_pub, arrive_pub
    
    # 节点初始化
    rospy.init_node('chinese_processor', anonymous=True)
    
    try:
        # 创建发布者
        arrive_pub = rospy.Publisher('/voiceWords', String, queue_size=10)  # 语音反馈
        nav_end_pub = rospy.Publisher('nav_end_topic', Int32, queue_size=10)  # 导航终点
        operator_pub = rospy.Publisher('operator_topic', String, queue_size=10)  # 运算符
        
        # 创建订阅者
        rospy.Subscriber("chinese_topic", String, chinese_callback)
        
        rospy.loginfo("[系统启动] 中文指令处理器已就绪")
        rospy.loginfo("[等待指令] 正在监听 chinese_topic...")
        rospy.spin()
        
    except rospy.ROSInterruptException:
        rospy.logerr("[系统异常] ROS中断触发")
    except Exception as e:
        rospy.logfatal(f"[系统崩溃] 未处理的异常: {str(e)}")


# ======================
# 程序入口
# ======================
if __name__ == '__main__':
    try:
        chinese_subscriber()
    except KeyboardInterrupt:
        rospy.loginfo("[系统关闭] 用户主动终止程序")
