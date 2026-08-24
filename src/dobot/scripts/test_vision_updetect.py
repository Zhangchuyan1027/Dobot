#!/usr/bin/env python
#coding: utf-8
import rospy
from sensor_msgs.msg import Image
import cv2
from cv_bridge import CvBridge
from std_msgs.msg import String
import threading
import Queue
# flag = 0
_flag = 999
list = []
sec = 0
dict_data = {"address_1":0,"address_2":0,"address_3":0,"address_4":0,"address_5":0,"address_6":0,"address_7":0,"address_8":0,"address_9":0}

####################  多线程接受摄像头数据，发布数据，已弃用  ###############################
class CameraPublisher(threading.Thread):
    def __init__(self):
        threading.Thread.__init__(self)
        self.bridge = CvBridge()
        self.image_pub = rospy.Publisher('/camera/image_raw',Image,queue_size=10)
        self.cap = cv2.VideoCapture(0)
        self.frame_queue = Queue.Queue(maxsize=2)
        self.running_flag = True
    
    def run(self):
        rate = rospy.Rate(20)
        while self.running_flag and not rospy.is_shutdown():
            ret, frame = self.cap.read()
            if ret:
                if self.frame_queue.full():
                    try:
                        self.frame_queue.get_nowait()
                    except Queue.Empty:
                        pass
                self.frame_queue.put(frame)
            else:
                rospy.logwarn("获取摄像头帧失败")
            rate.sleep()
    
    def stop(self):
        self.running_flag = False
        self.cap.release()



class ImageProcessor(threading.Thread):
    def __init__(self,camera_publisher):
        threading.Thread.__init__(self)
        self.camera_pub = camera_publisher
        self.bridge = CvBridge()
        self.pub = rospy.Publisher('/address',String,queue_size=2)
        self.running = True
    


    def run(self):
        global flag , _flag ,list ,sec
        rate = rospy.Rate(20)
        while self.running and not rospy.is_shutdown():
            try:
                # 阻塞式获取，确保获取到帧
                frame = self.camera_pub.frame_queue.get(timeout=1.0)
                img_msg = self.bridge.cv2_to_imgmsg(frame, "bgr8")
                self.camera_pub.image_pub.publish(img_msg)

                self.check_topic_exists()

                if (_flag == 1) and (sec != flag):
                    rospy.signal_shutdown("")
                    exit()
                if flag >= 1 and sec == 0:
                    _flag = 1
                    sec = flag
            except Queue.Empty:
                rospy.logwarn("队列为空")
            except Exception as e:
                rospy.logerr("处理错误: %s", str(e))
            rate.sleep()

    def stop(self):
        self.running = False
    

    def check_topic_exists(self):
        global flag,list
        published_topics = rospy.get_published_topics()
        # 遍历话题列表
        for topic, msg_type in published_topics:
            # print(topic,list)
            if topic == "/fujian" and (1 not in list):
                rospy.logwarn("福建")
                flag = 1
                self.pub.publish('/fujian')
                list.append(1)
            if topic == "/guangdong" and (2 not in list):
                rospy.logwarn("广东")
                flag = 2
                self.pub.publish('/guangdong')
                list.append(2)
            if topic == "/jiangsu" and (3 not in list):
                rospy.logwarn("江苏")
                flag = 3
                self.pub.publish('/jiangsu')
                list.append(3)
            if topic == "/sichuan" and (4 not in list):
                rospy.logwarn("四川")
                flag = 4
                self.pub.publish('/sichuan')
                list.append(4)
            if topic == "/anhui" and (5 not in list):
                rospy.logwarn("安徽")
                flag = 5
                self.pub.publish('/anhui')
                list.append(5)
            if topic == "/henan" and (6 not in list):
                rospy.logwarn("河南")
                flag = 6
                self.pub.publish('/henan')
                list.append(6)
            if topic == "/hunan" and (7 not in list):
                rospy.logwarn("湖南")
                flag = 7
                self.pub.publish('/hunan')
                list.append(7)
            if topic == "/zhejiang" and (8 not in list):
                rospy.logwarn("浙江")
                flag = 8
                self.pub.publish('/zhejiang')
                list.append(8)
            if topic == "/invalid_code" and (9 not in list):
                rospy.logwarn("lose_efficacy")
                flag = 9
                self.pub.publish('/lose_efficacy')
                list.append(9)

###############################   分割线  #########################################

def check_topic_exists():
        global flag,list
        published_topics = rospy.get_published_topics()
        # 遍历话题列表
        for topic, msg_type in published_topics:
            # print(topic,list)
            if topic == "/fujian":# and (1 not in list):
                if dict_data["address_1"]<=0:
                    rospy.logwarn("福建")
                    # flag = 1
                    pub.publish('/fujian')
                    # list.append(1)
                    dict_data["address_1"]=2500
            if topic == "/guangdong": #and (2 not in list):
                if dict_data["address_2"]<=0:
                    rospy.logwarn("广东")
                    # flag = 2
                    pub.publish('/guangdong')
                    # list.append(2)
                    dict_data["address_2"]=2500
            if topic == "/jiangsu": #and (3 not in list):
                if dict_data["address_3"]<=0:
                    rospy.logwarn("江苏")
                    # flag = 3
                    pub.publish('/jiangsu')
                    # list.append(3)
                    dict_data["address_3"]=2500
            if topic == "/sichuan": #and (4 not in list):
                if dict_data["address_4"]<=0:
                    rospy.logwarn("四川")
                    # flag = 4
                    pub.publish('/sichuan')
                    # list.append(4)
                    dict_data["address_4"]=2500
            if topic == "/anhui": #and (5 not in list):
                if dict_data["address_5"]<=0:    
                    rospy.logwarn("安徽")
                    # flag = 5
                    pub.publish('/anhui')
                    # list.append(5)
                    dict_data["address_5"]=2500
            if topic == "/henan": #and (6 not in list):
                if dict_data["address_6"]<=0:
                    rospy.logwarn("河南")
                    # flag = 6
                    pub.publish('/henan')
                    # list.append(6)
                    dict_data["address_6"]=2500
            if topic == "/hunan": #and (7 not in list):
                if dict_data["address_7"]<=0:
                    rospy.logwarn("湖南")
                    # flag = 7
                    pub.publish('/hunan')
                    # list.append(7)
                    dict_data["address_7"]=2500
            if topic == "/zhejiang": #and (8 not in list):
                if dict_data["address_8"]<=0:
                    rospy.logwarn("浙江")
                    # flag = 8
                    pub.publish('/zhejiang')
                    # list.append(8)
                    dict_data["address_8"]=2500
            if topic == "/invalid_code": #and (9 not in list):
                if dict_data["address_9"]<=0:
                    rospy.logwarn("lose_efficacy")
                    # flag = 9
                    pub.publish('/lose_efficacy')
                    # list.append(9)
                    dict_data["address_9"]=2500
        published_topics = []
if __name__ == "__main__":

    rospy.init_node('address_publisher',anonymous=True)
    rospy.loginfo("================= ready ==================")
##################################    多线程    ###########################################
    # camera_publisher = CameraPublisher()
    # image_processor = ImageProcessor(camera_publisher)
    # camera_publisher.start()
    # image_processor.start()

    # rospy.spin()

    # camera_publisher.stop()
    # image_processor.stop()
    # camera_publisher.join()
    # image_processor.join()
######################################   分割线   ############################################

    # image_pub = rospy.Publisher('/camera/image_raw',Image,queue_size=10)
    pub = rospy.Publisher('/address',String,queue_size=10)

    # bridge = CvBridge()
    # rate = rospy.Rate(10)
    

    # cap = cv2.VideoCapture(0)
    while not rospy.is_shutdown():
        # ret, frame = cap.read()
        # if ret:
            # img_msg = bridge.cv2_to_imgmsg(frame, "bgr8")
            # image_pub.publish(img_msg)
            check_topic_exists()
            if(dict_data["address_1"]>0):
                dict_data["address_1"]-=1
            if(dict_data["address_2"]>0):
                dict_data["address_2"]-=1
            if(dict_data["address_3"]>0):
                dict_data["address_3"]-=1
            if(dict_data["address_4"]>0):
                dict_data["address_4"]-=1
            if(dict_data["address_5"]>0):
                dict_data["address_5"]-=1
            if(dict_data["address_6"]>0):
                dict_data["address_6"]-=1
            if(dict_data["address_7"]>0):
                dict_data["address_7"]-=1
            if(dict_data["address_8"]>0):
                dict_data["address_8"]-=1
            if(dict_data["address_9"]>0):
                dict_data["address_9"]-=1
            # if (_flag == 1) and (sec != flag):
            #     rospy.signal_shutdown("")
            #     exit()
            # if flag >= 1 and sec == 0:
            #     _flag = 1
            #     sec = flag
            
    # cap.release()
