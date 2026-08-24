#!/usr/bin/env python
#coding:utf-8
import rospy
from geometry_msgs.msg import PoseWithCovarianceStamped
from std_msgs.msg import Header
from actionlib_msgs.msg import *
import math,time
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal,MoveBaseActionResult
from actionlib_msgs.msg import GoalID  
import actionlib
from std_msgs.msg import *
from geometry_msgs.msg import Twist		# 导入Twist数据类型，小乌龟的速度消息类型为geometry_msgs/Twist
from actionlib import SimpleActionClient
from dobot.srv import SetHOMECmd,SetPTPCommonParams,SetPTPCommonParamsRequest

from std_srvs.srv import Empty

def clear_costmaps():
    try:
        # 创建一个服务代理并调用它
        clear_costmaps_service = rospy.ServiceProxy('/move_base/clear_costmaps', Empty)
        response = clear_costmaps_service()
        rospy.loginfo("清理代价地图!")
    except rospy.ServiceException as e:
        rospy.loginfo("调用 move_base/clear_costmaps 服务时出错: %s" % e)


def set_zero():
    try:
        # 创建一个服务代理并调用它
        client = rospy.ServiceProxy('DobotServer/SetHOMECmd',SetHOMECmd)
        response = client()
        rospy.loginfo("机械臂回正!")
    except rospy.ServiceException as e:
        rospy.loginfo("调用 move_base/clear_costmaps 服务时出错: %s" % e)

def Set_PTPCommonParams(velocity,acceleration):
    try:
        # 创建一个服务代理并调用它
        PTPclient = rospy.ServiceProxy('DobotServer/SetPTPCommonParams',SetPTPCommonParams)
        request = SetPTPCommonParamsRequest()
        request.isQueued = 0
        request.velocityRatio = velocity
        request.accelerationRatio = acceleration

        resp = PTPclient.call(request)
        rospy.loginfo("修改机械臂参数!")
    except rospy.ServiceException as e:
        rospy.loginfo("调用 move_base/clear_costmaps 服务时出错: %s" % e)

x=1
y=1
z=1
w=1
nav_status = 0

def shutdown():
    rospy.loginfo("Stopping the robot...")
    move_base.cancel_goal()
    rospy.sleep(2)
    # Stop the robot

def pub_vel(vx,vz):
    pub_vel = rospy.Publisher('/cmd_vel',Twist,queue_size=10)
    twist = Twist()
    twist.linear.x = vx
    twist.angular.z = vz

    pub_vel.publish(twist)

# def pose_pub(x_pos,y_pos,z_pos,w_pos):

#     pose_msg=PoseWithCovarianceStamped()
#     pose_msg.header.frame_id = "map"
#     pose_msg.pose.pose.position.x = x_pos
#     pose_msg.pose.pose.position.y = y_pos
#     pose_msg.pose.covariance[0] = 0.25
#     pose_msg.pose.covariance[6 * 1 + 1] = 0.25
#     pose_msg.pose.covariance[6 * 5 + 5] = 0.06853891945200942
#     pose_msg.pose.pose.orientation.z = z_pos
#     pose_msg.pose.pose.orientation.w = w_pos
#     # pose_msg.pose.pose.orientation.z = math.sin(alpha/2)
#     # pose_msg.pose.pose.orientation.w = math.cos(alpha/2)
#     initial_pose_pub.publish(pose_msg)

# def PoseCallBack(msg):
#     global x,y,z,w
# 	#订阅到的坐标信息
#     x = msg.pose.pose.position.x
#     y = msg.pose.pose.position.y
# 	#订阅到的四元数的信息，用来表示朝向
#     z = msg.pose.pose.orientation.z
#     w = msg.pose.pose.orientation.w

    # print(x,y,z,w)




# def change_pose(yaw,tagert):
#     global nav_status
#     if(yaw>0.05+tagert):
#         pub_vel(0,-1.0)
#     elif(yaw<-0.05+tagert):
#         pub_vel(0,1.0)
#     elif(yaw>=-0.05+tagert and yaw<=0.05+tagert):
#         pub_vel(0,0)
#         pose_pub(x,y,z,w)
#         rospy.sleep(2)
#         nav_status = 0
#         rospy.loginfo("重定位")


# def move(x,y,z,w):
#     global nav_status
#     # 发送移动目标点
#     goal_pose=MoveBaseGoal()
#     goal_pose.target_pose.header.frame_id="map"

#     goal_pose.target_pose.pose.position.x = x
#     goal_pose.target_pose.pose.position.y = y
#     goal_pose.target_pose.pose.position.z = 0.0

#     goal_pose.target_pose.pose.orientation.x = 0
#     goal_pose.target_pose.pose.orientation.y = 0
#     goal_pose.target_pose.pose.orientation.z = z
#     goal_pose.target_pose.pose.orientation.w = w

#     move_base.send_goal(goal_pose)
#     #等待超时，单位 秒
#     finished_within_time = move_base.wait_for_result(rospy.Duration(100))
#     # 如果超时取消本目标点的导航，进入下一步
#     if not finished_within_time:
#         move_base.cancel_goal()
#         rospy.loginfo("Timed out achieving goal")
#     else:
#         # 否则导航完成，获取状态
#         state = move_base.get_state()
#         # 如果返回GoalStatus.SUCCEEDED，则导航成功
#         if state == GoalStatus.SUCCEEDED:
#             state = True
#             nav_status = 1
#             rospy.loginfo("成功到达目标点!")
#             clear_costmaps()
#             # rospy.loginfo("清理代价地图")
#             return state

if __name__ == '__main__':
    rospy.init_node("nav")
    #创建MoveBaseAction client

    initial_pose_pub = rospy.Publisher('initialpose', PoseWithCovarianceStamped, queue_size=1)
    rospy.Subscriber('/amcl_pose',PoseWithCovarianceStamped,PoseCallBack,queue_size=10)

    rospy.Subscriber('imu_angle',Float32,YawCallback,queue_size=1)


    move_base=actionlib.SimpleActionClient('move_base',MoveBaseAction)
    #等待MoveBaseAction server启动
    rospy.wait_for_service('/move_base/clear_costmaps')  # 确保服务可用
    move_base.wait_for_server(rospy.Duration(30))

    pose_pub(x,y,z,w)
    rospy.sleep(2)

    move(1.519,0.448,-0.252,0.967)
    print(nav_status)
    pose_pub(x,y,z,w)
    rospy.sleep(2)
    nav_status = 0
    rospy.loginfo("重定位")
    # while nav_status == 1:
        # change_pose(yaw,0)

    # move(2.97,-0.26,0.68,0.73)
    # print(nav_status)
    # pose_pub(x,y,z,w)
    # rospy.sleep(2)
    # nav_status = 0
    # rospy.loginfo("重定位")
    # while nav_status == 1:
        # change_pose(yaw,1.57)


    # move(-0.384,0.773,-0.67,0.738)
    # print(nav_status)
    # while nav_status == 1:
    #     change_pose(yaw,0.005)
