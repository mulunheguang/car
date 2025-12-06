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
                        "text": "先判断纸上的是物品还是算式，如果是算式计算该算式并输出一个数表示计算结果,如果是物品请从图片中识别不同物品，如识别到香蕉给我输出阿拉伯数字1，识别到苹果给我输出阿拉伯数字2，识别到梨给我输出阿拉伯数字3，识别到葡萄给我输出阿拉伯数字4，要求：只能返回一个数字，不要有除数字外的任何东西，只返回一个数字表示结果。"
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
            # 1) 智谱有时会返回 <|begin_of_box|>6<|end_of_box|>
            m = re.search(r'<\|begin_of_box\|>(\d+)<\|end_of_box\|>', content)
            if m:
                return m.group(1)
            # 2) 抓取第一个阿拉伯数字
            m2 = re.search(r'(\d+)', content)
            if m2:
                return m2.group(1)
            # 3) 回退：中文数字到阿拉伯数字的简单映射
            zh_map = {
                '零': '0','一': '1','二': '2','三': '3','四': '4',
                '五': '5','六': '6','七': '7','八': '8','九': '9','十': '10'
            }
            for zh, num in zh_map.items():
                if zh in content:
                    return num
            # 4) 最后兜底，仍返回原文本（上层可决定如何处理）
            return content.strip()
        else:
            print("No content found in the response.")
            return None
    except Exception as e:
        print("Error parsing response: %s" % e)
        return None


def upload_image_to_oss():
    # 您提供的凭证信息
    access_key_id = 'XXXXXXXXXXXXX'
    access_key_secret = 'XXXXXXXXXX'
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





