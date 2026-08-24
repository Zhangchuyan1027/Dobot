#!/usr/bin/env python
# encoding:utf-8

import rospy
from geometry_msgs.msg import Twist, Quaternion
from std_msgs.msg import String
from nav_msgs.msg import Odometry
import tf
from math import radians, copysign
import PyKDL
from math import pi
import math,time
from check_angular_imu import *
from check_linear_imu import *
from sensor_msgs.msg import Range
from control1 import *
from nav1 import *
from apriltag_ros.msg import *
from pid import *
from config import *




###获取和处理定位二维码数据
def Domsg(msg):
        ###只识别最左边的定位码

        global tag_to_camera_x,tag_to_camera_y
        if(msg.detections == []):
               tag_to_camera_y = 0
        #        rospy.loginfo("没有发现定位码!")
        else:
                tag_to_camera_x = msg.detections[0].pose.pose.pose.position.x
                tag_to_camera_z = msg.detections[0].pose.pose.pose.position.y
                tag_to_camera_y = msg.detections[0].pose.pose.pose.position.z
                tag_id[0] = msg.detections[0].id[0]
                rospy.loginfo("原始坐标%.4f,%.4f,%.4f",tag_to_camera_x,tag_to_camera_z,tag_to_camera_y)
                print(tag_id[0])

def check_tag_id(id_left,id_right,tag_id):
        global id_xpos_error,id_ypos_error
        print(222)
        print(tag_id[0])


        if(tag_id[0]==id_left):
                rospy.loginfo("定位码正确")
                id_xpos_error = -tag_to_camera_x*1000-50.85-30
                id_ypos_error = -tag_to_camera_y*1000+40
                if(id_ypos_error<-280):
                        id_ypos_error = -280
                rospy.loginfo("需要转到的位置x:%.2fy:%.2f,原始坐标%.2f",id_xpos_error,id_ypos_error,tag_to_camera_x)


        if(tag_id[0]==id_right):
                rospy.loginfo("定位码错误,矫正机械臂x偏移量")
                bag_x = tag_to_camera_x-0.07##快递相对相机的X坐标
                id_xpos_error = -(tag_to_camera_x -0.13)*1000
                print(id_xpos_error)
                if id_xpos_error > 130:
                       id_xpos_error = 130
                id_ypos_error = -tag_to_camera_y*1000-40-30
                if(id_ypos_error<-280):
                        id_ypos_error = -280
                rospy.loginfo("需要转到的位置x:%.2fy:%.2f,原始坐标%.2f",id_xpos_error,id_ypos_error,tag_to_camera_x)
      

address_list = []
def address(msg):
        address_list.append(msg.data)
        rospy.loginfo(address_list)
        print(address_list)

if __name__ == '__main__':
        
        #2025/5/5 10:39 label
        # PTP_client(1,-5.816,-212.992,-40.655,1.610)
        PTP_client(1,260,0,-80.655,1.610)  #下
        # PTP_client(1,260,0,110.655,1.610)    #起 
        #end label

        rospy.sleep(1)
        tag_id = [0]
        rospy.init_node("text")
        tag_detections = rospy.Subscriber("/tag_detections",AprilTagDetectionArray,Domsg,queue_size=1000)
        #等待MoveBaseAction server启动
        # rospy.wait_for_service('/move_base/clear_costmaps')  # 确保服务可用        
        rospy.wait_for_service('DobotServer/SetHOMECmd')
        rospy.wait_for_service('DobotServer/SetPTPCommonParams')
        sub = rospy.Subscriber("/address",String,address)

        Set_PTPCommonParams(100,200)    ###      设置机械臂参数

        # while not tag_id[0]:
        #         print(tag_id)
        #         pass
        
        
        # set_zero() #机械臂复位
        # PTP_client(1,-40,-175.25,-15.142,1.610) #临时测试位置1
        # rospy.sleep(8)
        # PTP_client(1,-40,-185.25,-105.142,1.610) #临时测试位置2
        
        
        #2025/5/5 10:39 label
        check_tag_id(4,8,tag_id)
        rospy.sleep(1)
        PTP_client(1,-40,-175.25,-15.142,1.610) #临时测试位置1
        rospy.sleep(3)
        Grab111(id_xpos_error,-140, grab_action_one_z, grab_action_one_r,1)
        rospy.sleep(4)
        PTP_client(1,-40,-185.25,-105.142,1.610)
        rospy.sleep(8)
        Grabout(id_xpos_error,-140, grab_action_two_z, grab_action_two_r,1)
        #end label

        # rospy.spin()
        # # rospy.sleep(1)
        # # throw()







        
        