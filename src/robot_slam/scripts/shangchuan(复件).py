# -*- coding:utf-8 -*-
import json
import os
import time
import requests  # 用于发送 HTTP 请求
import oss2  # 用于阿里云OSS操作
import concurrent.futures


def chat_with_image(image_url):
    api_key = "sk-1def98b08c3d4fc8938f4184bc648c4f"
    base_url = "https://dashscope.aliyuncs.com/compatible-mode/v1/chat/completions"

    headers = {
        "Authorization": "Bearer " + api_key,
        "Content-Type": "application/json"
    }

    data = {
        "model": "qwen-vl-max-latest",
        "messages": [
            {
                "role": "user",
                "content": [
                    {"type": "text", "text": "先判断纸上的是二维码还是中文数字还是算式，如果是算式计算该算式并输出一个数表示计算结果，如果是二维码或者中文数字则返回数字0，只能返回一个数字，不要有除数字外的任何东西，只返回一个数字表示结果"},
                    {"type": "image_url", "image_url": {"url": image_url}}
                ]
            }
        ]
    }

    response = requests.post(base_url, headers=headers, data=json.dumps(data))

    if response.status_code == 200:
        # 解析响应的JSON数据
        result = response.json()
        print(result)
        # 提取并打印 content 内容
        if 'choices' in result and len(result['choices']) > 0:
            return result['choices'][0]['message']['content']
        else:
            print("No content found in the response.")
    else:
        print("Error: %s" % response.text)


#def upload_image_to_oss():
    """
    上传图片到阿里云OSS，并返回公开的URL地址。
    参数:
    - access_key_id: 阿里云Access Key ID
    - access_key_secret: 阿里云Access Key Secret
    - bucket_name: OSS Bucket名称
    - region: OSS地域
    - file_name: 图片文件的名称
    - file_path: 本地图片文件的路径
    返回:
    - 图片的公开URL
    """
    #access_key_id = 'xXXXXXXX'
    #access_key_secret = 'XXXXX'
    #bucket_name = 'XXXXX'
    #region = 'oss-cn-beijing'
    #file_name = 'dog_and_girl.jpeg'
    #file_path = 'XXXXXX'

    # 创建认证对象
    #auth = oss2.Auth(access_key_id, access_key_secret)

    # 创建Bucket对象
    #bucket = oss2.Bucket(auth, 'https://{}.aliyuncs.com'.format(region), bucket_name)

    #def upload():
        # 上传图片到指定的Bucket目录下
        #bucket.put_object_from_file('images/{}'.format(file_name), file_path)

        # 设置文件为公共读，以便获取URL时可以访问
        #bucket.put_object_acl('images/{}'.format(file_name), oss2.OBJECT_ACL_PUBLIC_READ)

        # 构建公开访问的URL
        #return 'https://{}.{}.aliyuncs.com/images/{}'.format(bucket_name, region, file_name)

    # 使用线程池执行上传操作，并设置超时时间
    #with concurrent.futures.ThreadPoolExecutor() as executor:
        #future = executor.submit(upload)
        #try:
            #url = future.result(timeout=8)  # 设置超时时间为8秒
            #return url
        #except concurrent.futures.TimeoutError:
            #print("上传超时")
            #return None

def upload_image_to_oss():
    # 您提供的凭证信息
    access_key_id = 'XXXXXX'
    access_key_secret = 'XXXXXX'
    bucket_name = 'xiaochetuxiang'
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




