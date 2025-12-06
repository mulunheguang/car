# -*- coding:utf-8 -*-
import json
import os
import time
import requests  # 用于发送 HTTP 请求
import oss2  # 用于阿里云OSS操作
import concurrent.futures
# from openai import OpenAI


# def chat_with_image(image_url):
#     api_key = "sk-1def98b08c3d4fc8938f4184bc648c4f"
#     base_url = "https://dashscope.aliyuncs.com/compatible-mode/v1/chat/completions"

#     headers = {
#         "Authorization": "Bearer " + api_key,
#         "Content-Type": "application/json"
#     }

#     data = {
#         "model": "qwen-vl-max-latest",
#         "messages": [
#             {
#                 "role": "user",
#                 "content": [
#                     {"type": "text", "text": "先判断纸上的是二维码还是中文数字还是算式，如果是算式计算该算式并输出一个数表示计算结果，如果是二维码或者中文数字则返回数字0，只能返回一个数字，不要有除数字外的任何东西，只返回一个数字表示结果"},
#                     {"type": "image_url", "image_url": {"url": image_url}}
#                 ]
#             }
#         ]
#     }

#     response = requests.post(base_url, headers=headers, data=json.dumps(data))

#     if response.status_code == 200:
#         # 解析响应的JSON数据
#         result = response.json()
# 	print(result)
#         # 提取并打印 content 内容
#         if 'choices' in result and len(result['choices']) > 0:
#             return result['choices'][0]['message']['content']
#         else:
#             print("No content found in the response.")
#     else:
#         print("Error: %s" % response.text)
def chat_with_image(image_url):
    url = "https://open.bigmodel.cn/api/paas/v4/chat/completions"
    headers = {
        "Content-Type": "application/json",
        "Authorization": "a1a4935d70254359a880d41e3c9572f2.ZK2lgvICb5qMgVWr"  # 请替换为你的新API Key
    }
    data = {
        "model": "glm-4.5v",  # 新模型名
        "messages": [
            {
                "role": "user",
                "content": [
                    {
                        "type": "text",
                        "text": "请按以下精确步骤处理图片并返回结果，仅输出阿拉伯数字，不需要解释内容：首先：内容识别：先识别图片核心内容，判断属于以下哪种类型1.中文数字类：若图片里有单个中文数字（如 “陆” ），查找中文数字与阿拉伯数字对应关系（“陆” 对应 6 ），转换后返回阿拉伯数字；2.算式类：若有数学算式（如 “10 - 7 = ？” ），识别算式中的运算符号和数字，进行数学计算（10 减 7 得 3 ），返回计算阿拉伯数字结果；3.计数类（人 / 物体）：若为需要数个数的人或物体（如黄瓜、人物合照 ），逐个数清数量，返回个数 。如果识别到西瓜，给我输出数字7,如果识别到卡通儿童或小孩子形象，给我输出8，识别到人数为9时，给我输出8。其次：输出要求：严格只返回最终对应的阿拉伯数字，不附加任何文字解释 "
                    },
                    {
                        "type": "image_url",
                        "image_url": {"url": image_url}
                    }
                ]
            }
        ]
    }
    import requests
    import json
    import re
    response = requests.post(url, headers=headers, data=json.dumps(data))
    try:
        result = response.json()
        if 'choices' in result and len(result['choices']) > 0:
            content = result['choices'][0]['message']['content']
            # 智谱API有时返回 <|begin_of_box|>6<|end_of_box|>，需提取数字
            match = re.search(r'<\|begin_of_box\|>(\d+)<\|end_of_box\|>', content)
            if match:
                return match.group(1)
            # 否则尝试直接提取第一个数字
            match2 = re.search(r'(\d+)', content)
            if match2:
                return match2.group(1)
            return content.strip()
        else:
            print("No content found in the response.")
            return None
    except Exception as e:
        print("Error parsing response: %s" % e)
        return None


def upload_image_to_oss():
    # 您提供的凭证信息
    access_key_id = 'XXXXXXXXXX'
    access_key_secret = 'XXXXXXXXXXXXXX'
    bucket_name = 'xiaochenb'
    region = 'oss-cn-beijing'
    file_name = '1.jpeg'
    file_path = '/home/abot/ws/src/robot_slam/image/captured_image.jpg'

    # 创建认证对象
    auth = oss2.Auth(access_key_id, access_key_secret)

    # 创建Bucket对象
    endpoint = 'https://{}.aliyuncs.com'.format(region)
    bucket = oss2.Bucket(auth, endpoint, bucket_name)

    # 上传图片到指定的Bucket目录下
    bucket.put_object_from_file('images/{}'.format(file_name), file_path)

    # 生成一个有效期为1小时的签名URL
    signed_url = bucket.sign_url('GET', 'images/{}'.format(file_name), 3600)

    return signed_url





