#!/usr/bin/env python2
# -*- coding: utf-8 -*-

import os
import time
import json
import base64
import hmac
import hashlib
import datetime
import urllib
import websocket
import subprocess
import threading
import rospy
import sys
reload(sys)
sys.setdefaultencoding('utf-8')
from std_msgs.msg import String

class XfyunASR:
    def __init__(self, app_id, api_key, api_secret):
        self.app_id = app_id
        self.api_key = api_key
        self.api_secret = api_secret
    
    def get_auth_url(self, host, path):
        now = datetime.datetime.utcnow()
        date = now.strftime('%a, %d %b %Y %H:%M:%S GMT')
        signature_origin = "host: {}\ndate: {}\nGET {} HTTP/1.1".format(host, date, path)
        signature_sha = hmac.new(self.api_secret, signature_origin, digestmod=hashlib.sha256).digest()
        signature_sha_base64 = base64.b64encode(signature_sha)
        authorization_origin = 'api_key="{}", algorithm="hmac-sha256", headers="host date request-line", signature="{}"'.format(self.api_key, signature_sha_base64)
        authorization = base64.b64encode(authorization_origin)
        url = 'wss://{}{}?authorization={}&date={}&host={}'.format(host, path, urllib.quote(authorization), urllib.quote(date), host)
        return url

    def record_audio(self, duration=6, timeout=10):
        temp_file = "/tmp/xfyun_command.wav"
        print "准备录音..."
        # 直接尝试录音，不做 arecord -l 检查
        cmd = "rec -r 16000 -c 1 -b 16 {} trim 0 {}".format(temp_file, duration)
        try:
            proc = subprocess.Popen(cmd, shell=True)
            timer = threading.Timer(timeout, lambda p: p.terminate(), [proc])
            try:
                timer.start()
                proc.wait()
            finally:
                timer.cancel()
        except Exception as e:
            print "录音进程异常: {}".format(e)
            return None
        print "录音完成"
        if not os.path.exists(temp_file) or os.path.getsize(temp_file) < 1000:
            print "录音失败，请检查麦克风！"
            return None
        return temp_file

    def recognize(self):
        audio_file = self.record_audio()
        if not audio_file:
            print "录音失败，允许手动输入。"
            terminal = raw_input("手动输入终点(11/12/13): ")
            try:
                terminal = int(terminal)
                return terminal, None
            except:
                return None, None
        host = 'iat-api.xfyun.cn'
        path = '/v2/iat'
        url = self.get_auth_url(host, path)
        params = {
            "common": {"app_id": self.app_id},
            "business": {
                "language": "zh_cn",
                "domain": "iat",
                "accent": "mandarin"
            },
            "data": {
                "status": 0,
                "format": "audio/L16;rate=16000",
                "encoding": "raw"
            }
        }
        try:
            ws = websocket.create_connection(url)
            with open(audio_file, 'rb') as f:
                audio_data = f.read()
            frame_size = 1280
            for i in range(0, len(audio_data), frame_size):
                frames = audio_data[i:i+frame_size]
                status = 0 if i == 0 else (2 if i + frame_size >= len(audio_data) else 1)
                params["data"]["status"] = status
                params["data"]["audio"] = base64.b64encode(frames)
                ws.send(json.dumps(params))
                time.sleep(0.04)
            result = ""
            while True:
                response = ws.recv()
                print "收到响应..."
                resp_dict = json.loads(response)
                if resp_dict["code"] != 0:
                    print "识别失败: {}".format(resp_dict)
                    return None, None
                if "data" in resp_dict and "result" in resp_dict["data"]:
                    if "ws" in resp_dict["data"]["result"]:
                        for word in resp_dict["data"]["result"]["ws"]:
                            for cw in word["cw"]:
                                result += cw["w"]
                if resp_dict["data"]["status"] == 2:
                    break
            ws.close()
            return self.parse_command(result)
        except Exception as e:
            print "识别出错: {}".format(e)
            terminal = raw_input("手动输入终点(11/12/13): ")
            try:
                terminal = int(terminal)
                return terminal, None
            except:
                return None, None

    def parse_command(self, text):
        print "识别结果: {}".format(text)
        terminal = None
        if "11" in text or "十一" in text:
            terminal = 11
        elif "12" in text or "十二" in text:
            terminal = 12
        elif "13" in text or "十三" in text:
            terminal = 13
        operation = None
        if "加" in text or "+" in text:
            operation = "add"
        elif "减" in text or "-" in text:
            operation = "sub"
        elif "乘" in text or "×" in text:
            operation = "mul"
        elif "除" in text or "÷" in text or "/" in text:
            operation = "div"
        return terminal, operation
                


