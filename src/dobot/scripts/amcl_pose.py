#!/usr/bin/env python
#coding:utf-8
import rospy
from geometry_msgs.msg import PoseWithCovarianceStamped
from std_msgs.msg import Header
from actionlib_msgs.msg import *
import math,time
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal,MoveBaseActionResult
import actionlib  
from std_msgs.msg import *
from geometry_msgs.msg import Twist		# 导入Twist数据类型，小乌龟的速度消息类型为geometry_msgs/Twist

x=1
y=1
z=1
w=1
a=0
status=0
yaw = 0

bias = -0.3
# x:-0.3581,y=-0.92 z=0 w=1
def pub_vel(vx,vz):
    pub_vel = rospy.Publisher('/cmd_vel',Twist,queue_size=10)
    twist = Twist()
    twist.linear.x = vx
    twist.angular.z = vz

    pub_vel.publish(twist)

def pose_pub(x_pos,y_pos,z_pos,w_pos):

    pose_msg=PoseWithCovarianceStamped()
    pose_msg.header.frame_id = "map"
    pose_msg.pose.pose.position.x = x_pos
    pose_msg.pose.pose.position.y = y_pos
    pose_msg.pose.covariance[0] = 0.25
    pose_msg.pose.covariance[6 * 1 + 1] = 0.25
    pose_msg.pose.covariance[6 * 5 + 5] = 0.06853891945200942
    pose_msg.pose.pose.orientation.z = z_pos
    pose_msg.pose.pose.orientation.w = w_pos
    # pose_msg.pose.pose.orientation.z = math.sin(alpha/2)
    # pose_msg.pose.pose.orientation.w = math.cos(alpha/2)

    initial_pose_pub.publish(pose_msg)

def PoseCallBack(msg):
    global x,y,z,w
	#订阅到的坐标信息
    x = msg.pose.pose.position.x
    y = msg.pose.pose.position.y
	#订阅到的四元数的信息，用来表示朝向
    z = msg.pose.pose.orientation.z
    w = msg.pose.pose.orientation.w



def GoalStatusCallback(msg):
    global status
    status = msg.status.status

def YawCallback(msg):
    global yaw
    yaw = msg.data
    # print(yaw)

if __name__ == '__main__':
    #初始化节点
    rospy.init_node("initialpose_node")
    initial_pose_pub = rospy.Publisher('initialpose', PoseWithCovarianceStamped, queue_size=1)
    rospy.Subscriber('/amcl_pose',PoseWithCovarianceStamped,PoseCallBack,queue_size=10)
    rospy.Subscriber('/move_base/result',MoveBaseActionResult,GoalStatusCallback,queue_size=1)
    rospy.Subscriber('imu_angle',Float32,YawCallback,queue_size=1)

    move_base = actionlib.SimpleActionClient("/move_base", MoveBaseAction)  

    rospy.loginfo("Waiting for move_base action server...")  
 
        # 60s等待时间限制  
    move_base.wait_for_server(rospy.Duration(60))  
    rospy.loginfo("Connected to move base server")  

    rate = rospy.Rate(10)

    while not rospy.is_shutdown():
        # state = move_base.get_state()  
        # pub_vel(-0.25,0)
        if(status==3):
            if(yaw>0.05+bias):
                pub_vel(0,-1.0)
            elif(yaw<-0.05+bias):
                pub_vel(0,1.0)
            elif(yaw>=-0.05+bias and yaw<=0.05+bias):
                pub_vel(0,0)
                pose_pub(x,y,z,w)
                time.sleep(3)
                status=5
        # if(status==4):
        #         pub_vel(-0.5,0)
        if(status==5):
            print(status)
            time.sleep(1)

        # rate.sleep() 
