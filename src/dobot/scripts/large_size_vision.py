#!/usr/bin/env python
# -*- coding: utf-8 -*-
import sys
import cv2
import pytesseract
import rospy
import numpy as np
from sensor_msgs.msg import Image
import os

# Tesseract配置
pytesseract.pytesseract.tesseract_cmd = '/usr/bin/tesseract'
os.environ['TESSDATA_PREFIX'] = '/usr/share/tesseract-ocr/tessdata'

# 目标省份白名单
TARGET_PROVINCES = [u'福建', u'广东', u'江苏', u'四川', 
                   u'安徽', u'湖南', u'河南', u'浙江',u'福 建', u'广 东', u'江 苏', u'四 川', 
                   u'安 徽', u'湖 南', u'河 南', u'浙 江']
WHITELIST_CHARS = ''.join(TARGET_PROVINCES)

def resize_to_optimal(img):
    """智能缩放至Tesseract最优识别尺寸"""
    height, width = img.shape[:2]
    # 假设文字区域占图像高度的1/3~1/2
    char_height = height // 3
    # 目标字符高度调整为40px（根据实际效果微调）
    scale_factor = 40.0 / char_height if char_height > 0 else 1.0
    return cv2.resize(img, None, fx=scale_factor, fy=scale_factor, 
                     interpolation=cv2.INTER_CUBIC)

def correct_common_errors(text):
    """常见OCR错误修正"""
    replacements = {
        '讧': '江',  
        '冮': '江',
    }
    return ''.join([replacements.get(c, c) for c in text])

def enhanced_ocr_processing(frame):
    """优化后的OCR处理流程"""
    # 1. 智能缩放
    resized = resize_to_optimal(frame)
    
    # 2. 灰度化 + 自适应二值化
    gray = cv2.cvtColor(resized, cv2.COLOR_BGR2GRAY)
    _, thresh = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    
    # 3. 边缘锐化
    laplacian = cv2.Laplacian(thresh, cv2.CV_8U, ksize=3)
    sharpened = cv2.addWeighted(thresh, 1.5, laplacian, -0.5, 0)
    
    # 4. OCR识别配置
    WHITELIST_CHARS = u''.join(TARGET_PROVINCES).encode('utf-8')
    config = (
        '--oem 3 --psm 6 '
        '-c tessedit_char_whitelist={} '  # Python 2字符串格式化
        'tessedit_use_multiprocessing=1'
    ).format(WHITELIST_CHARS)
    
    # 5. 执行识别
    raw_text = pytesseract.image_to_string(
        sharpened,
        lang='chi_sim',
        config=config
    )
    
    # 6. 结果后处理
    return correct_common_errors(raw_text.strip())

def main():
    rospy.init_node('enhanced_ocr_node')
    image_pub = rospy.Publisher('/image_view/image_raw', Image, queue_size=10)
    
    # 摄像头配置
    cap = cv2.VideoCapture(0)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)  # 适当提高分辨率有利于大字体识别
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
    cap.set(cv2.CAP_PROP_FPS, 30)
    
    try:
        while not rospy.is_shutdown():
            ret, frame = cap.read()
            if not ret:
                break
            
            # 发布原始图像
            ros_img = Image()
            ros_img.header.stamp = rospy.Time.now()
            ros_img.height, ros_img.width = frame.shape[:2]
            ros_img.encoding = "bgr8"
            ros_img.data = frame.tostring()
            image_pub.publish(ros_img)
            
            # OCR处理
            text = enhanced_ocr_processing(frame)
            if text:
                print(u"识别结果: {}".format(text).encode('utf-8'))
                
                # 目标省份检测
                detected = next((p for p in TARGET_PROVINCES if p in text), None)
                if detected:
                    print(u"发现目标: {}".format(detected).encode('utf-8'))
                    cap.release()
                    rospy.signal_shutdown("识别成功")
                    sys.exit(0)
            
            # 退出检测
            if cv2.waitKey(1) & 0xFF == ord('q'):
                break
                
    finally:
        cap.release()
        cv2.destroyAllWindows()

if __name__ == "__main__":
    main()
