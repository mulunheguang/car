#!/usr/bin/env python
# -*- coding: utf-8 -*-
import rospy
import serial
import time
from std_msgs.msg import String
#设置串口参数
serialPort = "/dev/shoot"
baudRate =9600
ser =serial.Serial(port=serialPort,baudrate=baudRate,parity="N",bytesize=8,stopbits=1)
if __name__ == '__main__':
    try:
        #发送射击命令
        ser.write(b'\x55\x01\x12\x00\x00\x00\x01\x69')
        print 'shoot'
        time.sleep(0.1)
        #发送停止射击命令
        ser.write(b'\x55\x01\x11\x00\x00\x00\x01\x68')
        #进入ROS循环
        rospy.spin()
    except:
        pass
