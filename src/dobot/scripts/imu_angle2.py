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
from config import *


dis_current=0
error = 0
###获取和处理定位二维码数据
def Domsg(msg):
        ###只识别最左边的定位码
        global tag_id,tag_to_camera_x,tag_to_camera_y
        if(msg.detections == []):
               tag_to_camera_y = 0
        #        rospy.loginfo("没有发现定位码!")
        else:
                tag_to_camera_x = msg.detections[0].pose.pose.pose.position.x
                tag_to_camera_z = msg.detections[0].pose.pose.pose.position.y
                tag_to_camera_y = msg.detections[0].pose.pose.pose.position.z
                tag_id = msg.detections[0].id[0]
                # print(tag_id)

###获取左超声波数据
def sonar0_data(sonar0):
        global dis_left
        dis_left = sonar0.range 

###获取右超声波数据
def sonar1_data(sonar1):
        global dis_right,dis_current,set_flag
        dis_right = sonar1.range 

        if dis_left-dis_right>0.1:
                       dis_current = dis_right
                       set_flag = 'right'
        elif dis_right-dis_left>0.1:
                       dis_current = dis_left
                       set_flag = 'left'
        else :
                       dis_current = dis_left
                       set_flag = 'mid'

####获取位姿回调函数
def PoseCallBack(msg):
    global x,y,z,w
	#订阅到的坐标信息
    x = msg.pose.pose.position.x
    y = msg.pose.pose.position.y
	#订阅到的四元数的信息，用来表示朝向
    z = msg.pose.pose.orientation.z
    w = msg.pose.pose.orientation.w


####获取偏航角回调函数
def YawCallback(msg):
    global yaw
    yaw = msg.data*57.3

####发布速度命令
def pub_vel(vx,vz):
    twist = Twist()
    twist.linear.x = vx
    twist.angular.z = vz

    vel_cmd.publish(twist)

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

    initial_pose_pub.publish(pose_msg)

#####位姿调整
def move_change(dis,vx):
        rate = rospy.Rate(10)   # 10Hz
        while not rospy.is_shutdown():
                if(vx>=0):
                        pub_vel(vx,0)
                        if(dis_current<dis):
                                pub_vel(0,0)
                                break
                        rate.sleep()
                if(vx<0):
                        pub_vel(vx,0)
                        if(dis_current>=dis):
                                pub_vel(0,0)
                                break
                        rate.sleep()

####检查定位码是否正确
def check_tag_id(id_left,id_right):
        global id_xpos_error,id_ypos_error
        print('111')
        if(tag_id==id_left):
                rospy.loginfo("定位码正确")
                id_xpos_error = -(tag_to_camera_x+0.01)*1000
                id_ypos_error = -tag_to_camera_y*1000-40-30
                if(id_ypos_error<-290):
                        id_ypos_error = -290
                rospy.loginfo("需要转到的位置x:%.2fy:%.2f,原始坐标%.2f",id_xpos_error,id_ypos_error,tag_to_camera_x)
        elif(tag_id==id_right):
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

def Check_Tag_Id(id):
                global id_xpos_error,id_ypos_error
                rospy.loginfo("定位码正确")
                bag_x = tag_to_camera_x-0.07##快递相对相机的X坐标
                id_xpos_error = -(tag_to_camera_x -0.13)*1000
                print(id_xpos_error)
                if id_xpos_error > 130:
                       id_xpos_error = 130
                id_ypos_error = -tag_to_camera_y*1000-40-30
                if(id_ypos_error<-280):
                        id_ypos_error = -280
                rospy.loginfo("需要转到的位置x:%.2fy:%.2f,原始坐标%.2f",id_xpos_error,id_ypos_error,tag_to_camera_x)

###
def Check_TagAndPosition(tag_left,tag_right):
        if(yaw>0):
                CalibrateAngular(180-yaw)
        elif(yaw<0):
                CalibrateAngular(-2)
        tag_position_change(0.12,0.05,'none')
        tag_position_change(0.12,0.05,'move')
        tag_position_change(0.12,0.1,'back')####0.1

        check_tag_id(tag_left,tag_right)##检查定位码ID

def Check_TagAndPositionNoYaw(tag_left,tag_right):
        tag_position_change(0.12,0.05,'none')
        tag_position_change(0.12,0.05,'move')
        tag_position_change(0.12,0.05,'back')

        check_tag_id(tag_left,tag_right)##检查定位码ID

def grab_and_set_first(dis):
        move_change(dis,0.25)###定位到一段距离
        CalibrateAngular(-90-yaw)##校准
        move_back(-0.08,-6)
        time.sleep(1.5)
        CalibrateAngular((3.14-yaw/57.3)*57.3)###后加的
        Check_TagAndPosition(14,15)

        # tag_position_change(0.24,0.1,'move')####0.1
        # pose_pub(3.44,-0.59,0.99,0.01)#1号抓取点
        pose_pub(x,y,z,w)
        # CalibrateAngular(0-yaw)
        time.sleep(.1)
        # move(3.64,-0.01,-0.98,0.15)#4号抓取点
        Grab_first()###抓取第一个
        time.sleep(5)
        Grab_second()###抓取第二个
        time.sleep(10)####等待抓取完毕
        print(1)
        tag_position_change(0.17,0.05,'move')
        print(2)
        if yaw>0:
                CalibrateAngular(6)
        print(3)
        move_turn(0.2,4)###规划路径
        time.sleep(.1)
        print(4)        
        CalibrateAngular(-90-yaw)##校准
        print(5)
        move(3.55,-0.66,-0.52,0.85)
        pose_pub(x,y,z,w)
        pub_vel(1,0)
        time.sleep(1)
        print("准备扔")
        throw()
        pose_pub(x,y,z,w)
        time.sleep(6)

def grab_and_set_sencond(dis):
        move_change(dis,-0.15)###定位到一段距离
        CalibrateAngular(-90-yaw)##校准

        move_back(-0.08,-6)
        Check_TagAndPosition(8,9)
        pose_pub(x,y,z,w)
        tag_position_change(0.13,0.1,'move')####0.1
        pose_pub(3.64,-0.23,-0.99,0.04)#2号抓取点
        time.sleep(10)
        Grab_first()###抓取第一个
        time.sleep(1)
        Grab_second()
        time.sleep(10)####等待抓取完毕
        print(1)
        tag_position_change(0.21,0.05,'move')
        print(2)
        if yaw>0:
                CalibrateAngular(6)
        print(3)
        move_turn(0.2,4)###规划路径
        time.sleep(.1)
        print(4)        
        CalibrateAngular(-90-yaw)##校准
        print(5)
        move(3.55,-0.66,-0.52,0.85)
        pose_pub(x,y,z,w)
        pub_vel(1,0)
        time.sleep(1)
        print("准备扔")
        throw()
        pose_pub(x,y,z,w)
        time.sleep(6)

def  grab_and_set_third():
       move(3.62,-0.17,-0.98,0.14)#3号抓取点
       

def grab_error_mb(dis,x1,y1,z1,w1,tag_left,tag_right):
        move_change(dis,-0.15)#倒车
        move_back(-0.08,-6)
        Check_TagAndPosition(tag_left,tag_right)

        pose_pub(x1,y1,z1,w1)
        Grab_table(id_xpos_error, id_ypos_error, grab_action_one_z, grab_action_one_r,1)
        Place_Table_first(grab_table_down_x, grab_table_down_y, grab_table_down_z, grab_table_down_r)
        Grab_table(id_xpos_error, id_ypos_error, grab_action_two_z, grab_action_two_r,2)
        Place_Table_second(grab_table_up_x, grab_table_up_y, grab_table_up_z, grab_table_up_r)
        time.sleep(10)
        if yaw<0:
                CalibrateAngular(-5)

def set_error_mb():
        move_change(0.05,0.1)
        Grab_Carup(grab_table_up_x,grab_table_up_y,grab_table_up_z,grab_table_up_r,set_flag)
        Grab_Cardown(grab_table_down_x,grab_table_down_y,grab_table_down_z,grab_table_down_r,set_flag)
        time.sleep(6)

def grab_Lshelf_mb(x1,y1,z1,w1,tag_left,tag_right):
        move_turn_left(0,10,2.7)#校准

        CalibrateAngular((3.14-yaw/57.3)*57.3)
        Check_TagAndPosition(tag_left,tag_right)
        
        pose_pub(x1,y1,z1,w1)###AMCL重定位
        Grab_table(id_xpos_error, id_ypos_error, grab_action_one_z, grab_action_one_r,1)
        Place_Table_first(grab_table_down_x, grab_table_down_y, grab_table_down_z, grab_table_down_r)
        Grab_table(id_xpos_error, id_ypos_error, grab_action_two_z, grab_action_two_r,2)
        Place_Table_second(grab_table_up_x, grab_table_up_y, grab_table_up_z, grab_table_up_r)
        time.sleep(10)
        tag_position_change(0.28,0.05,'back')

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
            rospy.loginfo("清理代价地图")
            return state
        
def start_to_four():
        ####从出发点开始跑路
        pose_pub(start_position[0],start_position[1],start_position[2],start_position[3])##初始点校准
        time.sleep(2)
        # set_zero()
        move_turn_start(0.4,11)
        time.sleep(.1)
        move_turn_right(0.27,-8,-0.5)
        time.sleep(.1)
        move_turn_left(0.27,8,-0.2)
        time.sleep(.1)
        # move(0.79,0.67,0.01,0.99)
        # time.sleep(2)
        move(shelf_position[0],shelf_position[1],shelf_position[2],shelf_position[3])##货架点
        pose_pub(shelf_position[0],shelf_position[1],shelf_position[2],shelf_position[3])
        pose_pub(x,y,z,w)
        move_turn_right(0,-15,-2.0)
        CalibrateAngular(-100-yaw)##校准
        grab_and_set_first(error_box_1)#无效邮件第一次放置
        grab_and_set_sencond(error_box_2)#无效邮箱第二次放置
        # #####

def start_to_error():
        grab_error_mb(error_box_3,three_position[0],three_position[1],three_position[2],three_position[3],7,8)#第三波抓取
        move_turn_right_correct(0.1,-11,2.6)####调整
        move_turn_left(0.3,5,2.9)####调整
        move_turn_right_correct(0.4,-1,2.6)####调整
        move(mb_position[0],mb_position[1],mb_position[2],mb_position[3])#放置区第一个回收箱附件坐标
        move_turn_right_correct(0,-15,1.9)###头转到回收箱
        CalibrateAngular(90-yaw)###头转到回收箱
        set_error_mb()####放置快递
        CalibrateAngular(90-yaw)###头转到回收箱
        move_turn_right(-0.15,-8,0.2)
        time.sleep(.2)
        move_turn_right(0.4,-3,-0.5)
        move_turn_left(0.3,8,-0.2)
        pose_pub(x,y,z,w)####重定位
        time.sleep(1)
        move(shelf_position[0],shelf_position[1],shelf_position[2],shelf_position[3])##货架点
        move_turn_right(0,-15,-1.5)
        CalibrateAngular(-90-yaw)##校准

def start_to_next():
        CalibrateLinear(0.52)
        grab_error_mb(error_box_4,four_position[0],four_position[1],four_position[2],four_position[3],6,7)#第四波抓取
        move_turn_right(0.06,-11,2.1)
        move_turn_left(0.16,11,2.9)
        move(mb_position[0],mb_position[1],mb_position[2],mb_position[3])#放置区第一个回收箱附件坐标
        move_turn_right_correct(0,-15,1.75)###头转到回收箱
        set_error_mb()####放置快递
        CalibrateAngular(90-yaw)###头转到回收箱
        move_turn_right(-0.15,-8,0.2)
        time.sleep(.2)
        move_turn_right(0.4,-3,-0.5)
        move_turn_left(0.3,8,-0.2)
        pose_pub(x,y,z,w)
        time.sleep(2)
        move(Lshelf_postion[0],Lshelf_postion[1],Lshelf_postion[2],Lshelf_postion[3])##左货架点1号位置

def start_to_Lshelf():
        grab_Lshelf_mb(four_position[0],four_position[1],four_position[2],four_position[3],4,5)
        move(mb_position[0],mb_position[1],mb_position[2],mb_position[3])#放置区第一个回收箱附件坐标
        move_turn_right_correct(0,-15,1.8)###头转到回收箱
        CalibrateAngular(90-yaw)###头转到回收箱
        set_error_mb()####放置快递
        CalibrateAngular(90-yaw)###头转到回收箱

        move_change(0.15,0.25)###定位到一段距离

        move_turn_right(-0.15,-8,0.2)
        time.sleep(.2)
        move_turn_right(0.4,-3,-0.5)
        move_turn_left(0.3,8,-0.2)
        
        pose_pub(x,y,z,w)
        time.sleep(2)
        move(Lshelf_postion_next[0],Lshelf_postion_next[1],Lshelf_postion_next[2],Lshelf_postion_next[3])##左货架点1号位置

def start_to_Lshelf_next():
        grab_Lshelf_mb(four_position[0],four_position[1],four_position[2],four_position[3],3,4)
        move(mb_position[0]-0.05,mb_position[1],mb_position[2],mb_position[3])#放置区第一个回收箱附件坐标

        move_turn_right_correct(0,-15,1.8)###头转到回收箱
        CalibrateAngular(90-yaw)###头转到回收箱
        set_error_mb()####放置快递
        CalibrateAngular(90-yaw)###头转到回收箱

        move_change(0.15,0.25)###定位到一段距离

        move_turn_right(-0.15,-8,0.2)
        time.sleep(.2)
        move_turn_right(0.4,-3,-0.5)
        move_turn_left(0.3,8,-0.2)
        pose_pub(x,y,z,w)
        time.sleep(2)
        move(Lshelf_postion_last[0],Lshelf_postion_last[1],Lshelf_postion_last[2],Lshelf_postion_last[3])##左货架点2号位置

def start_to_Lshelf_last():
        grab_Lshelf_mb(four_position[0],four_position[1],four_position[2],four_position[3],2,3)
        ##########
        move_turn_left_correct(0.3,9,-2.5)
        time.sleep(.1)
        move_turn_right(0.05,-8,-3.0)
        # time.sleep(.1)
        # move_turn_right_correct(0.4,-6,2.6)
        ##############V5.0
        move(mb_position[0]-0.05,mb_position[1],mb_position[2],mb_position[3])#放置区第一个回收箱附件坐标
        move_turn_right_correct(0,-15,1.75)###头转到回收箱
        CalibrateAngular(90-yaw)###头转到回收箱
        set_error_mb()####放置快递
        CalibrateAngular(90-yaw)###头转到回收箱

        move_change(0.15,0.25)###定位到一段距离

        move_turn_right(-0.15,-8,0.2)
        time.sleep(.2)
        move_turn_right(0.4,-3,-0.5)
        move_turn_left(0.3,8,-0.2)
        pose_pub(x,y,z,w)
        time.sleep(2)
        move(Lshelf_postion_end[0],Lshelf_postion_end[1],Lshelf_postion_end[2],Lshelf_postion_end[3])##左货架点3号位置

def start_to_Lshelf_end():
        move_turn_left(0,10,2.7)#校准
        CalibrateAngular((3.14-yaw/57.3)*57.3)
        Check_TagAndPosition(1,2)
        Grab_table(id_xpos_error, id_ypos_error, grab_action_one_z, grab_action_one_r,1)###抓取第一个
        Place_Table_first(grab_table_down_x, grab_table_down_y, grab_table_down_z, grab_table_down_r)###放置第一个
        Grab_table(id_xpos_error, id_ypos_error, grab_action_two_z, grab_action_two_r,2)###抓取第二个
        Place_Table_second(grab_table_up_x, grab_table_up_y, grab_table_up_z, grab_table_up_r)###放置第二个


        pose_pub(end_position[0],end_position[1],end_position[2],end_position[3])
        time.sleep(8)
        move_turn_left_correct(0.2,3,-2.5)
        time.sleep(.1)
        CalibrateLinear(0.3)
        move_turn_right(0.05,-8,-3.0)
        # move_turn_left_correct(0.3,7,-2.5)
        # time.sleep(.1)
        # CalibrateLinear(0.3)
        # move_turn_right(0.05,-8,-3.0)
        move(2.17,0.282,0.97,0.24)
        move(mb_position_end[0],mb_position_end[1],mb_position_end[2],mb_position_end[3])#放置区第一个回收箱附件坐标
        move_turn_right_correct(0,-15,1.75)###头转到回收箱
        CalibrateAngular(90-yaw)###头转到回收箱
        set_error_mb()####放置快递

def move_turn(vx,vz):
    rate = rospy.Rate(10)   # 10Hz
    while not rospy.is_shutdown():
        pub_vel(vx,vz)
        if vx>0:
                if(yaw/57.3+1.57>0):
                        pub_vel(0,0)
                        print("stop")
                        break
        elif vx<0:
                if(yaw/57.3<0):
                        pub_vel(0,0)
                        print("stop")
                        break
        rate.sleep()

def move_turn_left(vx,vz,angle):
    rate = rospy.Rate(10)   # 10Hz
    while not rospy.is_shutdown():
        pub_vel(vx,vz)
        if(yaw/57.3>angle):
            pub_vel(0,0)
            print("左转结束")
            break
        rate.sleep()

def move_turn_left_correct(vx,vz,angle):
    rate = rospy.Rate(10)   # 10Hz
    while not rospy.is_shutdown():
        pub_vel(vx,vz)
        if(yaw/57.3>0):
               yaw_now = (angle-0.25)*57.3
        if(yaw/57.3<0):
                yaw_now = yaw
        if(yaw_now/57.3>angle):
            pub_vel(0,0)
            print("左转结束")
            break
        rate.sleep()

def move_turn_right(vx,vz,angle):   #右转
    rate = rospy.Rate(10)   # 10Hz
    while not rospy.is_shutdown():
        pub_vel(vx,vz)
        if(yaw/57.3<angle):
            pub_vel(0,0)
            print("右转结束")
            break
        rate.sleep()

def move_turn_right_correct(vx,vz,angle):  #右转弯校准
    rate = rospy.Rate(10)   # 10Hz
    while not rospy.is_shutdown():
        pub_vel(vx,vz)
        if(yaw/57.3<0):
                yaw_now = (angle+0.2)*57.3
        if(yaw/57.3>0):    #弧度制和角度的转换
                yaw_now = yaw
        if(yaw_now/57.3<=angle):
        #     print(yaw_now)
            pub_vel(0,0)
            print("校准状态下的右转结束")
            break
        rate.sleep()

def move_turn_start(vx,vz):
    rate = rospy.Rate(100)   # 10Hz
    while not rospy.is_shutdown():
        pub_vel(vx,vz)
        if(yaw/57.3>0.6):
                        pub_vel(0,0)
                        print("stop")
                        break
        rate.sleep()

def move_turn_right_mb(vx,vz):
    rate = rospy.Rate(5)   # 10Hz
    while not rospy.is_shutdown():
        pub_vel(vx,vz)
        if(yaw/57.3<-0.7):
                        pub_vel(0,0)
                        print("stop")
                        break
        rate.sleep()

def tag_position_change(dis,vx,status):
    rate = rospy.Rate(10)   # 2Hz
    while not rospy.is_shutdown():
        if(status == 'move'):    
                if tag_to_camera_y>dis:
                        pub_vel(-vx,0)
                        rospy.loginfo("距离快递柜位置%f",tag_to_camera_y)
                elif tag_to_camera_y<=dis:
                                pub_vel(0,0)
                                rospy.loginfo("定位结束")      
                                break 
        elif (status == 'back'):
                if tag_to_camera_y<dis:
                        pub_vel(vx,0)
                        rospy.loginfo("距离快递柜位置%f",tag_to_camera_y)
                elif tag_to_camera_y>=dis:
                                pub_vel(0,0)
                                rospy.loginfo("定位结束")      
                                break 
                
        elif (status == 'none'):
                if tag_to_camera_y == 0:
                        pub_vel(vx,0)
                        break
                elif tag_to_camera_y > 0:
                                pub_vel(0,0)
                                rospy.loginfo("定位结束")      
                                break 
        rate.sleep()

def move_back(vx,vz):
    rate = rospy.Rate(5)   # 10Hz
    while not rospy.is_shutdown():
        pub_vel(vx,vz)
        print(yaw)
        if(yaw/57.3>0):
            pub_vel(0,0)
            print("stop")
            break
        rate.sleep()

def ji():
 ####从出发点开始跑路
        pose_pub(start_position[0],start_position[1],start_position[2],start_position[3])##初始点校准
        time.sleep(2)
        # set_zero()
        move_turn_start(0.4,11)
        time.sleep(.1)
        move_turn_right(0.27,-8,-0.5)
        time.sleep(.1)
        move_turn_left(0.27,8,-0.2)
        time.sleep(.1)
        # move(0.79,0.67,0.01,0.99)
        # time.sleep(2)
        move(shelf_position[0],shelf_position[1],shelf_position[2],shelf_position[3])##货架点
        pose_pub(shelf_position[0],shelf_position[1],shelf_position[2],shelf_position[3])
        pose_pub(x,y,z,w)
        move(3.44,-0.59,0.99,0.01)#1号抓取点

        
        grab_and_set_first(error_box_1)#无效邮件第一次放置
        grab_and_set_sencond(error_box_2)#无效邮箱第二次放置
        # #####
       

if __name__ == '__main__':
        rospy.init_node("text")
        sonar0 = rospy.Subscriber("sonar0",Range,sonar0_data,queue_size=100)
        sonar1 = rospy.Subscriber("sonar1",Range,sonar1_data,queue_size=100)
        amcl_pose = rospy.Subscriber('amcl_pose',PoseWithCovarianceStamped,PoseCallBack,queue_size=10)
        imu_angle = rospy.Subscriber('imu_angle',Float32,YawCallback,queue_size=100)
        tag_detections = rospy.Subscriber("/tag_detections",AprilTagDetectionArray,Domsg,queue_size=100)

        vel_cmd = rospy.Publisher('/cmd_vel',Twist,queue_size=10)
        initial_pose_pub = rospy.Publisher('initialpose', PoseWithCovarianceStamped, queue_size=1)
        move_base=actionlib.SimpleActionClient('move_base',MoveBaseAction)
        #等待MoveBaseAction server启动
        rospy.wait_for_service('/move_base/clear_costmaps')  # 确保服务可用        
        rospy.wait_for_service('DobotServer/SetHOMECmd')
        rospy.wait_for_service('DobotServer/SetPTPCommonParams')

        move_base.wait_for_server(rospy.Duration(30))
        Set_PTPCommonParams(100,200)###      设置机械臂参数


        # grab_and_set_first(error_box_1)#无效邮件第一次放置
        # grab_and_set_sencond(error_box_2)#无效邮箱第二次放置
        
        start_to_four()####抓前四个
        # start_to_error()###抓货架第二个
        # # start_to_next()
        # start_to_Lshelf()
        # start_to_Lshelf_next()  ####剪掉了0.1
        # start_to_Lshelf_last()
        # start_to_Lshelf_end()

        