# -*- coding:utf-8 -*-
import json
import requests

def _extract_number_from_text(content):
    import re
    m = re.search(r'<\|begin_of_box\|>(\d+)<\|end_of_box\|>', content)
    if m:
        return m.group(1)
    m2 = re.search(r'(\d+)', content)
    if m2:
        return m2.group(1)
    # 中文数字兜底
    zh_map = {'零':'0','一':'1','二':'2','三':'3','四':'4','五':'5','六':'6','七':'7','八':'8','九':'9','十':'10'}
    for zh, num in zh_map.items():
        if zh in content:
            return num
    return None

def riddle_to_number(text_1, text_2, text_3, text_4):
    """将四段文字谜语联合发送给大模型，返回阿拉伯数字字符串。"""
    url = "https://open.bigmodel.cn/api/paas/v4/chat/completions"
    headers = {
        "Content-Type": "application/json",
        "Authorization": "a1a4935d70254359a880d41e3c9572f2.ZK2lgvICb5qMgVWr"
    }
    prompt = (
        u"下面是四段文字线索，请先综合理解它们表达的同一谜底，再输出一个阿拉伯数字作为最终答案。\n"
        u"要求：只能返回一个阿拉伯数字，不要附加任何解释或其他字符。\n\n"
        u"线索1：{}\n"
        u"线索2：{}\n"
        u"线索3：{}\n"
        u"线索4：{}\n"
    ).format(text_1 or u"", text_2 or u"", text_3 or u"", text_4 or u"")

    data = {
        "model": "glm-4.5v",
        "messages": [
            {
                "role": "user",
                "content": [
                    {"type": "text", "text": prompt}
                ]
            }
        ]
    }

    try:
        resp = requests.post(url, headers=headers, data=json.dumps(data))
        result = resp.json()
        if 'choices' in result and len(result['choices']) > 0:
            content = result['choices'][0]['message']['content']
            num = _extract_number_from_text(content.strip())
            return num if num is not None else content.strip()
        return None
    except Exception as e:
        print("riddle_to_number error: %s" % e)
        return None


