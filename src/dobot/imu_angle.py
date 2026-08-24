#!/usr/bin/env python
# encoding:utf-8

import rospy
from geometry_msgs.msg import Twist, Quaternion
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

x_pos =0

id_xpos_error=0
id_ypos_error=0

dis_left=0
dis_right=0
x = 0
y = 0
z = 0
w = 0
yaw = 0

tag_to_camera_x=0
tag_to_camera_y=0
tag_to_camera_z=0
tag_id=0

error = 0

###获取和处理定位二维码数据
def Domsg(msg):
        ###只识别最左边的定位码
        global tag_id,tag_to_camera_x,tag_to_camera_y
        if(msg.detections == []):
               rospy.loginfo("没有发现定位码!")
        else:
                tag_to_camera_x = msg.detections[0].pose.pose.pose.position.x
                tag_to_camera_z = msg.detections[0].pose.pose.pose.position.y
                tag_to_camera_y = msg.detections[0].pose.pose.pose.position.z
                tag_id = msg.detections[0].id[0]

                # # print(tag_to_camera_x)
                # error = tag_to_camera_x-(-0.05)###定位偏差
                # # rospy.loginfo("当前机械臂偏差为%.3f",error)        
                # global x_pos
                # if error<0.01:
                #         x_pos = 40
                # if error>0.01:
                #         x_pos = -40        
                # else :
                #         error =0

###获取左超声波数据
def sonar0_data(sonar0):
        global dis_left
        dis_left = sonar0.range 

###获取右超声波数据
def sonar1_data(sonar1):
        global dis_right
        dis_right = sonar1.range 

def PoseCallBack(msg):
    global x,y,z,w
	#订阅到的坐标信息
    x = msg.pose.pose.position.x
    y = msg.pose.pose.position.y
	#订阅到的四元数的信息，用来表示朝向
    z = msg.pose.pose.orientation.z
    w = msg.pose.pose.orientation.w

def YawCallback(msg):
    global yaw
    yaw = msg.data*57.3
    # print(yaw)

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

def move_change(dis,vx):
        global error
        while not rospy.is_shutdown():
                if dis_left-dis_right>0.1:
                       dis_current = dis_right
                       error = 45
                elif dis_right-dis_left>0.1:
                       dis_current = dis_left
                       error = -45
                else :
                       dis_current = dis_left
                       error = 0
                if(vx>=0):
                        if(dis_current>=dis):
                                pub_vel(vx,0)
                                rospy.loginfo("dis_left:%f",dis_left)
                        elif(dis_current<dis):
                                pub_vel(0,0)
                                break
                if(vx<0):
                        if(dis_current<=dis):
                                pub_vel(vx,0)
                                rospy.loginfo("dis_left:%f",dis_left)
                        elif(dis_left>dis):
                                pub_vel(0,0)
                                break

def check_tag_id(id_left,id_right):
        global id_xpos_error,id_ypos_error
        if(tag_id==id_left):
                rospy.loginfo("定位码正确")
                id_xpos_error = -(tag_to_camera_x+0.01)*1000
                id_ypos_error = -tag_to_camera_y*1000-40-30
                if(id_ypos_error<-300):
                        id_ypos_error = -300
                rospy.loginfo("需要转到的位置x:%.2fy:%.2f,原始坐标%.2f",id_xpos_error,id_ypos_error,tag_to_camera_x)
        elif(tag_id==id_right):
                rospy.loginfo("定位码错误,矫正机械臂x偏移量")
                bag_x = tag_to_camera_x-0.07##快递相对相机的X坐标
                id_xpos_error = (tag_to_camera_x +0.18)*1000
                if id_xpos_error > 130:
                       id_xpos_error = 130
                id_ypos_error = -tag_to_camera_y*1000-40-30
                if(id_ypos_error<-275):
                        id_ypos_error = -275
                rospy.loginfo("需要转到的位置x:%.2fy:%.2f,原始坐标%.2f",id_xpos_error,id_ypos_error,tag_to_camera_x)

       

       

def grab_and_set_first(dis):

        move_change(dis,0.15)###定位到一段距离
        CalibrateAngular(-90-yaw)##校准
        CalibrateAngular(-90)###右转90度
        move_change(0.59,-0.1)###定位到抓取位置
        if(yaw>0):
                CalibrateAngular(180-yaw)
        elif(yaw<0):
                CalibrateAngular(-1)
                
        check_tag_id(9,10)##检查定位码ID

        Grab_table(id_xpos_error, id_ypos_error, grab_action_one_z, grab_action_one_r)###抓取第一个
        Place_Table_first(grab_table_down_x, grab_table_down_y, grab_table_down_z, grab_table_down_r)###放置第一个

        Grab_table(id_xpos_error, id_ypos_error, grab_action_two_z, grab_action_two_r)###抓取第二个
        Place_Table_second(grab_table_up_x, grab_table_up_y, grab_table_up_z, grab_table_up_r)###放置第二个
        pose_pub(x,y,z,w)###重定位
        time.sleep(10.5)
        move_change(0.47,0.1)
        CalibrateAngular(90)
        move_change(0.08,0.1)
        CalibrateAngular(-90-yaw)##校准
        Grab_Carup(grab_table_up_x,grab_table_up_y,grab_table_up_z,grab_table_up_r,error)
        Grab_Cardown(grab_table_down_x,grab_table_down_y,grab_table_down_z,grab_table_down_r,error)
        pose_pub(x,y,z,w)
        time.sleep(9)

def grab_and_set_sencond(dis):
        move_change(0.08,0.06)
        time.sleep(.1)
        move_change(dis,-0.15)
        CalibrateAngular(-90)
        move_change(0.59,-0.15)
        if(yaw>0):
                CalibrateAngular(180-yaw)
        elif(yaw<0):
                CalibrateAngular(-1)

        check_tag_id(8,9)##检查定位码ID
        
        Grab_table(id_xpos_error, id_ypos_error, grab_action_one_z, grab_action_one_r)
        Place_Table_first(grab_table_down_x, grab_table_down_y, grab_table_down_z, grab_table_down_r)

        Grab_table(id_xpos_error, id_ypos_error, grab_action_two_z, grab_action_two_r)
        Place_Table_second(grab_table_up_x, grab_table_up_y, grab_table_up_z, grab_table_up_r)
        pose_pub(x,y,z,w)
        time.sleep(10.5)
        move_change(0.47,0.1)
        CalibrateAngular(90)
        move_change(0.08,0.1)
        CalibrateAngular(-90-yaw)##校准
        Grab_Carup(grab_table_up_x,grab_table_up_y,grab_table_up_z,grab_table_up_r,error)
        Grab_Cardown(grab_table_down_x,grab_table_down_y,grab_table_down_z,grab_table_down_r,error)
        pose_pub(x,y,z,w)
        time.sleep(9)

def grab_error_mb(dis,x1,y1,z1,w1):
        move_change(dis,-0.15)#倒车
        CalibrateAngular(-90)
        move_change(0.59,-0.1)
        if(yaw>0):
                CalibrateAngular(180-yaw)
        elif(yaw<0):
                CalibrateAngular(-2)

        check_tag_id(7,8)##检查定位码ID


        Grab_table(id_xpos_error, id_ypos_error, grab_action_one_z, grab_action_one_r)
        Place_Table_first(grab_table_down_x, grab_table_down_y, grab_table_down_z+5, grab_table_down_r)
        Grab_table(id_xpos_error, id_ypos_error, grab_action_two_z, grab_action_two_r)
        Place_Table_second(grab_table_up_x, grab_table_up_y, grab_table_up_z+5, grab_table_up_r)
        pose_pub(x1,y1,z1,w1)
        time.sleep(11)

def grab_error_mb2(dis,x1,y1,z1,w1):
        global x_pos
        move_change(dis,-0.15)#倒车
        CalibrateAngular(-90)
        move_change(0.59,-0.1)
        if(yaw>0):
                CalibrateAngular(180-yaw)
        elif(yaw<0):
                CalibrateAngular(-2)

        check_tag_id(6,7)

        Grab_table(id_xpos_error, grab_action_one_y, grab_action_one_z, grab_action_one_r)
        Place_Table_first(grab_table_down_x, grab_table_down_y, grab_table_down_z+5, grab_table_down_r)
        Grab_table(id_xpos_error, grab_action_two_y, grab_action_two_z, grab_action_two_r)
        Place_Table_second(grab_table_up_x, grab_table_up_y, grab_table_up_z+5, grab_table_up_r)
        pose_pub(x1,y1,z1,w1)
        time.sleep(11)

def grab_to_last(dis):
        move_change(0.41,0.1)
        CalibrateAngular(90)
        CalibrateLinear(0.4)
        CalibrateAngular(90-yaw)##矫正
        move_change(dis,-0.15)
        move_change(dis,-0.15)
        CalibrateAngular(90)

        if(yaw>0):
                CalibrateAngular(180-yaw)
        elif(yaw<0):
                CalibrateAngular(-1)

        Grab_table(grab_action_one_x+x_pos, grab_action_one_y, grab_action_one_z, grab_action_one_r)
        Place_Table_first(grab_table_down_x, grab_table_down_y, grab_table_down_z, grab_table_down_r)

        Grab_table(grab_action_two_x+x_pos, grab_action_two_y, grab_action_two_z, grab_action_two_r)
        Place_Table_second(grab_table_up_x, grab_table_up_y, grab_table_up_z, grab_table_up_r)
        pose_pub(x,y,z,w)
        time.sleep(11)


def set_error_mb():
        move_change(0.05,0.1)
        Grab_Carup(grab_table_up_x,grab_table_up_y,grab_table_up_z,grab_table_up_r,error)
        Grab_Cardown(grab_table_down_x,grab_table_down_y,grab_table_down_z,grab_table_down_r,error)
        time.sleep(9)
        move_change(0.25,-0.15)

def move(x,y,z,w):
    global nav_status
    # 发送移动目标点
    goal_pose=MoveBaseGoal()
    goal_pose.target_pose.header.frame_id="map"

    goal_pose.target_pose.pose.position.x = x
    goal_pose.target_pose.pose.position.y = y
    goal_pose.target_pose.pose.position.z = 0.0

    goal_pose.target_pose.pose.orientation.x = 0
    goal_pose.target_pose.pose.orientation.y = 0
    goal_pose.target_pose.pose.orientation.z = z
    goal_pose.target_pose.pose.orientation.w = w

    move_base.send_goal(goal_pose)
    #等待超时，单位 秒
    finished_within_time = move_base.wait_for_result(rospy.Duration(100))
    # 如果超时取消本目标点的导航，进入下一步
    if not finished_within_time:
        move_base.cancel_goal()
        rospy.loginfo("Timed out achieving goal")
    else:
        # 否则导航完成，获取状态
        state = move_base.get_state()
        # 如果返回GoalStatus.SUCCEEDED，则导航成功
        if state == GoalStatus.SUCCEEDED:
            state = True
            nav_status = 1
            rospy.loginfo("成功到达目标点!")
            clear_costmaps()
            # rospy.loginfo("清理代价地图")
            return state
        
def start_to_four():
        ####从出发点开始跑路
        set_zero()##机械臂归零
        pose_pub(0.667,0.199,1,0)##初始点校准
        CalibrateAngular(45)##左转45度
        time.sleep(3)
        CalibrateLinear(0.2)##前进0.2m
        move(-1.273,0.026,0.983,0.182)##中途点
        pose_pub(x,y,z,w)
        CalibrateAngular(10)
        move(-2.817,0.423,1,0)##货架点
        pose_pub(x,y,z,w)
        CalibrateAngular(-90-yaw)##校准
        CalibrateLinear(0.25)##前进0.3m
        grab_and_set_first(0.26)#无效邮件第一次放置
        grab_and_set_sencond(0.36)#无效邮箱第二次放置
        # #####

def start_to_error():
        grab_error_mb(0.51,-3.207,0.778,0,1)#第三波抓取
        CalibrateAngular(-60)
        CalibrateLinear(0.2)
        move(-0.891,-0.151,0,1)#放置区第一个回收箱附件坐标
        CalibrateAngular(90-yaw)###头转到回收箱
        set_error_mb()####放置快递
        CalibrateAngular(-110)###头朝货架
        move(-2.817,0.423,1,0)##返回货架
        CalibrateAngular(-90-yaw)##校准
        

def start_to_last():
        CalibrateAngular(-yaw)##校准
        grab_to_last(0.66)
       

if __name__ == '__main__':
        rospy.init_node("text")
        sonar0 = rospy.Subscriber("sonar0",Range,sonar0_data,queue_size=10)
        sonar1 = rospy.Subscriber("sonar1",Range,sonar1_data,queue_size=10)
        amcl_pose = rospy.Subscriber('amcl_pose',PoseWithCovarianceStamped,PoseCallBack,queue_size=10)
        imu_angle = rospy.Subscriber('imu_angle',Float32,YawCallback,queue_size=1)
        tag_detections = rospy.Subscriber("/tag_detections",AprilTagDetectionArray,Domsg,queue_size=10)


        initial_pose_pub = rospy.Publisher('initialpose', PoseWithCovarianceStamped, queue_size=1)

        move_base=actionlib.SimpleActionClient('move_base',MoveBaseAction)
        #等待MoveBaseAction server启动
        rospy.wait_for_service('/move_base/clear_costmaps')  # 确保服务可用        
        rospy.wait_for_service('DobotServer/SetHOMECmd')

        move_base.wait_for_server(rospy.Duration(30))

        # grab_and_set_first(0.26)#无效邮件第一次放置
        # check_tag_id(6,7)
        # Grab_table(id_xpos_error, id_ypos_error, grab_action_one_z, grab_action_one_r)
        # Place_Table_first(grab_table_down_x, grab_table_down_y, grab_table_down_z, grab_table_down_r)

        # Grab_table(id_xpos_error, grab_action_two_y, grab_action_two_z, grab_action_two_r)
        # Place_Table_second(grab_table_up_x, grab_table_up_y, grab_table_up_z, grab_table_up_r)

        ###邮件放置

        #
        # grab_and_set_first(0.26)#无效邮件第一次放置
        # grab_and_set_sencond(0.36)#无效邮箱第二次放置
        start_to_four()
        start_to_error()
        
        CalibrateLinear(0.4)
        grab_error_mb2(0.63,-3.207,0.778,0,1)#第四波抓取
        CalibrateAngular(-60)
        CalibrateLinear(0.3)
        move(-0.891,-0.151,0,1)#放置区第一个回收箱附件坐标
        CalibrateAngular(90-yaw)###头转到回收箱
        set_error_mb()####放置快递
        CalibrateAngular(-110)###头朝货架
        CalibrateLinear(0.3)
        move(-2.817,0.423,1,0)##返回货架

        # start_to_last()


        

