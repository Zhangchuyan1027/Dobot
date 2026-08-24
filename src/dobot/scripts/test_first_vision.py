#!/usr/bin/env python
# -*- coding: utf-8 -*-  # 添加文件编码声明
import os
import cv2
import pytesseract
import rospy
import re
from sensor_msgs.msg import Image
from std_msgs.msg import Header
import numpy as np
import threading
import Queue
pytesseract.pytesseract.tesseract_cmd = '/usr/bin/tesseract'
os.environ['TESSDATA_PREFIX'] = '/usr/share/tesseract-ocr/tessdata'

def resize_to_optimal(img):
    height, width = img.shape[:2]
    char_height = height // 3
    scale_factor = 40.0 / char_height if char_height > 0 else 1.0
    return cv2.resize(img, None, fx=scale_factor, fy=scale_factor, 
                     interpolation=cv2.INTER_CUBIC)
class OCRWorker(threading.Thread):
    def __init__(self, queue):
        super(OCRWorker, self).__init__()
        self.queue = queue
        self.pattern = re.compile(ur'福建|广东|江苏|四川|安徽|湖南|河南|浙江')
        self.daemon = True
    def safe_print(self, text):
        """安全打印函数"""
        if isinstance(text, unicode): # type: ignore
            print(text.encode('utf-8', 'replace'))
        else:
            print(text)
    def run(self):
        while True:
            thresh = self.queue.get()
            try:
                text = pytesseract.image_to_string(thresh, lang='chi_sim', config='--psm=6')
                
                if not isinstance(text, unicode): # type: ignore
                    text = text.decode('utf-8', 'replace')
                self.safe_print(u"识别结果: {}".format(text.strip()))
                matches = self.pattern.findall(text)
                if matches:
                    self.safe_print(u"发现目标省份: {}".format(u", ".join(matches)))
                    rospy.signal_shutdown("")  #先关闭整个ros节点
                    exit(0)                   #然后退出整个程序，否则多线程提示错误，或者程序因为ros节点未关闭而继续运行
            except Exception as e:
                self.safe_print(u"OCR异常: {}".format(unicode(e))) # type: ignore
            finally:
                self.queue.task_done()
def my_test(cap):
    image_queue = Queue.Queue(maxsize=5)
    ocr_worker = OCRWorker(image_queue)
    ocr_worker.start()
    while not rospy.is_shutdown():
        ret, frame = cap.read()
        if not ret:
            print("无法获取图像帧")
            break
        # 发布ROS图像消息
        ros_frame = Image()
        ros_frame.header = Header(stamp=rospy.Time.now(), frame_id="Camera")
        ros_frame.width = 640
        ros_frame.height = 480
        ros_frame.encoding = "bgr8"
        ros_frame.step = 1920
        ros_frame.data = np.array(frame).tostring()
        image_pub.publish(ros_frame)
        # frame = resize_to_optimal(frame)
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        blurred = cv2.GaussianBlur(gray, (5, 5), 0)
        thresh = cv2.adaptiveThreshold(blurred, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C, 
                                     cv2.THRESH_BINARY, 11, 2)
        try:
            image_queue.put_nowait(thresh)
        except Queue.Full:
            pass
if __name__ == "__main__":
    rospy.init_node('test_first_vision', anonymous=True)
    image_pub = rospy.Publisher('/image_view/image_raw', Image, queue_size=10)
    cap = cv2.VideoCapture(0)
    try:
        my_test(cap)
    except KeyboardInterrupt:
        pass
    finally:
        cap.release()