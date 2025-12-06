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
def chat_with_image1(image_url):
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
                        "text": "请从图片中提取所有可见文字（包含中文/英文/数字/符号），按自然阅读顺序输出，不要添加解释或额外说明，只返回提取到的文字内容。"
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
    response = requests.post(url, headers=headers, data=json.dumps(data))
    try:
        result = response.json()
        if 'choices' in result and len(result['choices']) > 0:
            content = result['choices'][0]['message']['content']
            # 处理智谱AI的特殊格式 <|begin_of_box|>内容<|end_of_box|>
            import re
            # 提取可能存在的多个 box 内容
            boxes = re.findall(r'<\|begin_of_box\|>(.*?)<\|end_of_box\|>', content, flags=re.S)
            if boxes:
                cleaned = '\n'.join([b.strip() for b in boxes if b is not None])
                return cleaned.strip()
            # 若未匹配box，兜底移除散落的标记
            content = re.sub(r'<\|begin_of_box\|>|<\|end_of_box\|>', '', content)
            return content.strip()
        else:
            print("No content found in the response.")
            return None
    except Exception as e:
        print("Error parsing response: %s" % e)
        return None


def upload_image_to_oss1():
    # 您提供的凭证信息
    access_key_id = 'XXXXXXXXXX'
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





