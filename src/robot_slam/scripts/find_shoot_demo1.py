#!/usr/bin/env python
# -*- coding: utf-8 -*-
import rospy
from geometry_msgs.msg import Point
from geometry_msgs.msg import Twist
#创建一个类来处理对象位置消息
import serial
import time
from std_msgs.msg import String

# 设置串口和波特率
serialPort = "/dev/shoot"
baudRate = 9600

# 打开串口
ser = serial.Serial(port=serialPort, baudrate=baudRate, parity="N", bytesize=8, stopbits=1)

class object_position:
    def __init__(self):
            #初始化ROS节点
            rospy.init_node('object_position_node',anonymous=True)
            #订阅名为’/object_position_node'的话题，消息类型为Point, 回调函数为self.find_cb
            self.find_sub =rospy.Subscriber('/object_position',Point,self.find_cb)
            #创建一个发布者，发布Twist类型的消息到'/cmd_vel话题，设置队列大小为1000
            self.pub =rospy.Publisher("/cmd_vel",Twist,queue_size=1000)
    #回调函数，处理接收到的对象位置信息
    def find_cb(self,data):
          global flog0,flog1
          #获取接收到的Point消息
          point_msg= data
          #计算对象距离屏幕中心的偏移量
          flog0 =point_msg.x -320
          flog1 =abs(flog0)
          #如果偏移量大于0.5,则执行相应动作
          if abs(flog1) > 0.5:
                msg =Twist()
                #根据偏移量控制屏幕中心的偏移量
                msg.angular.z =-0.01 * flog0
                self.pub.publish(msg)
          #如果偏移量小于等于0.5,则打印"ok"
          elif abs(flog1) <= 0.5:
              #发送射击命令
	      ser.write(b'\x55\x01\x12\x00\x00\x00\x01\x69')
	      print 'shoot'
	      time.sleep(0.1)
		#发送停止射击命令
              ser.write(b'\x55\x01\x11\x00\x00\x00\x01\x68')                
if __name__ == '__main__':
    try:
        object_position = object_position()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass

