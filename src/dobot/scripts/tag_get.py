#!/usr/bin/env python
# encoding:utf-8
import rospy
from apriltag_ros.msg import *

def Domsg(msg):
        ###只识别最左边的定位码
        if(msg.detections == []):
            print(msg.detections)
        else:
            tag_to_camera_x = msg.detections[0].pose.pose.pose.position.x
            tag_to_camera_z = msg.detections[0].pose.pose.pose.position.y
            tag_to_camera_y = msg.detections[0].pose.pose.pose.position.z

            error = tag_to_camera_x-(-0.05)
            tag_id = msg.detections[0].id[0]
            print(tag_id)
            if error<0.01:
                  x_pos = 10

            if error>0.01:
                  x_pos = 10

            rospy.loginfo("定位码坐标:x:%f,y:%f,z:%f",tag_to_camera_x,tag_to_camera_y,tag_to_camera_z)

if __name__ == "__main__":
    rospy.init_node("TAG")
    sub = rospy.Subscriber("/tag_detections",AprilTagDetectionArray,Domsg,queue_size=10)
    rospy.spin()

