#!/usr/bin/env python
# encoding:utf-8
from std_msgs.msg import String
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
# from config_dianweiwlban import *
# from wzd import *

dis_current=0
error = 0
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


###获取左超声波数据
def sonar0_data(sonar0):
        global dis_left
        dis_left = sonar0.range 

###获取右超声波数据
def sonar1_data(sonar1):
        global dis_right,dis_current,error
        dis_right = sonar1.range 

        if dis_left-dis_right>0.1:
                       dis_current = dis_right
                       error = 45
        elif dis_right-dis_left>0.1:
                       dis_current = dis_left
                       error = -45
        else :
                       dis_current = dis_left
                       error = 0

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
    initial_pose_pub.publish(pose_msg)

def move_change(dis,vx):
        while not rospy.is_shutdown():
                if(vx>=0):
                        if(dis_current>=dis):
                                pub_vel(vx,0)
                        elif(dis_current<dis):
                                pub_vel(0,0)
                                break
                if(vx<0):
                        if(dis_current<=dis):
                                pub_vel(vx,0)
                        elif(dis_left>dis):
                                pub_vel(0,0)
                                break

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
      
# def check_tag_id(id_left,id_right,tag_id):
#         global id_xpos_error,id_ypos_error
#         print(222)
#         print(tag_id[0])


#         if(tag_id[0]==id_left):
#                 rospy.loginfo("定位码正确")
#                 id_xpos_error = -tag_to_camera_x*1000-50.85-30
#                 id_ypos_error = -tag_to_camera_y*1000+40
#                 if(id_ypos_error<-280):
#                         id_ypos_error = -280
#                 rospy.loginfo("需要转到的位置x:%.2fy:%.2f,原始坐标%.2f",id_xpos_error,id_ypos_error,tag_to_camera_x)


#         if(tag_id[0]==id_right):
#                 rospy.loginfo("定位码错误,矫正机械臂x偏移量")
#                 bag_x = tag_to_camera_x-0.07##快递相对相机的X坐标
#                 id_xpos_error = -(tag_to_camera_x -0.13)*1000
#                 print(id_xpos_error)
#                 if id_xpos_error > 130:
#                        id_xpos_error = 130
#                 id_ypos_error = -tag_to_camera_y*1000-40-30
#                 if(id_ypos_error<-280):
#                         id_ypos_error = -280
#                 rospy.loginfo("需要转到的位置x:%.2fy:%.2f,原始坐标%.2f",id_xpos_error,id_ypos_error,tag_to_camera_x)

#start_position
def grab_and_set_first(dis):

        move_change(dis,0.25)###定位到一段距离
        CalibrateAngular(-90-yaw)##校准
        CalibrateAngular(-90)###右转90度
        move_change(0.55,-0.1)###定位到抓取位置
        if(yaw>0):
                CalibrateAngular(180-yaw)
        elif(yaw<0):
                CalibrateAngular(-1)
        tag_position_change(0.26,0.05)
        check_tag_id(6,7)##检查定位码ID

        Grab_table(id_xpos_error, id_ypos_error, grab_action_one_z, grab_action_one_r,1)###抓取第一个
        Place_Table_first(grab_table_down_x, grab_table_down_y, grab_table_down_z, grab_table_down_r)###放置第一个

        Grab_table(id_xpos_error, id_ypos_error, grab_action_two_z, grab_action_two_r,2)###抓取第二个
        Place_Table_second(grab_table_up_x, grab_table_up_y, grab_table_up_z, grab_table_up_r)###放置第二个
        pose_pub(x,y,z,w)###重定位
        time.sleep(13)####等待抓取完毕
        CalibrateAngular(2)
        move_turn(0.05,6)###规划路径
        time.sleep(.1)
        CalibrateAngular(-90-yaw)##校准
        move_change(0.05,0.1)
        CalibrateAngular(-90-yaw)##校准
        Grab_Carup(grab_table_up_x,grab_table_up_y,grab_table_up_z,grab_table_up_r,error)
        Grab_Cardown(grab_table_down_x,grab_table_down_y,grab_table_down_z,grab_table_down_r,error)
        pose_pub(x,y,z,w)
        time.sleep(9)

def grab_and_set_sencond(dis):
        move_change(dis,-0.15)###定位到一段距离
        CalibrateAngular(-90-yaw)##校准
        move_change(dis,-0.15)
        CalibrateAngular(-90)
        move_change(0.55,-0.15)
        if(yaw>0):
                CalibrateAngular(180-yaw)
        elif(yaw<0):
                CalibrateAngular(-1)
        tag_position_change(0.25,0.05)
        check_tag_id(8,9)##检查定位码ID
        
        Grab_table(id_xpos_error, id_ypos_error, grab_action_one_z, grab_action_one_r,1)
        Place_Table_first(grab_table_down_x, grab_table_down_y, grab_table_down_z, grab_table_down_r)

        Grab_table(id_xpos_error, id_ypos_error, grab_action_two_z, grab_action_two_r,2)
        Place_Table_second(grab_table_up_x, grab_table_up_y, grab_table_up_z, grab_table_up_r)
        pose_pub(x,y,z,w)
        time.sleep(13)
        # CalibrateAngular(2)
        move_turn(0.07,6)###规划路径
        time.sleep(.1)
        CalibrateAngular(-90-yaw)##校准
        move_change(0.05,0.1)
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
        tag_position_change(0.26,0.05)
        check_tag_id(7,8)##检查定位码ID


        Grab_table(id_xpos_error, id_ypos_error, grab_action_one_z, grab_action_one_r,1)
        Place_Table_first(grab_table_down_x, grab_table_down_y, grab_table_down_z+5, grab_table_down_r)
        Grab_table(id_xpos_error, id_ypos_error, grab_action_two_z, grab_action_two_r,2)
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
        tag_position_change(0.26,0.05)
        check_tag_id(6,7)

        Grab_table(id_xpos_error, grab_action_one_y, grab_action_one_z, grab_action_one_r,1)
        Place_Table_first(grab_table_down_x, grab_table_down_y, grab_table_down_z+5, grab_table_down_r)
        Grab_table(id_xpos_error, grab_action_two_y, grab_action_two_z, grab_action_two_r,2)
        Place_Table_second(grab_table_up_x, grab_table_up_y, grab_table_up_z+5, grab_table_up_r)
        pose_pub(x1,y1,z1,w1)
        time.sleep(12)
        CalibrateAngular(-2)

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

        Grab_table(grab_action_one_x+x_pos, grab_action_one_y, grab_action_one_z, grab_action_one_r,1)
        Place_Table_first(grab_table_down_x, grab_table_down_y, grab_table_down_z, grab_table_down_r)

        Grab_table(grab_action_two_x+x_pos, grab_action_two_y, grab_action_two_z, grab_action_two_r,2)
        Place_Table_second(grab_table_up_x, grab_table_up_y, grab_table_up_z, grab_table_up_r)
        pose_pub(x,y,z,w)
        time.sleep(12)
        CalibrateAngular(-2)

def set_error_mb():
        move_change(0.05,0.1)
        Grab_Carup(grab_table_up_x,grab_table_up_y,grab_table_up_z,grab_table_up_r,error)
        Grab_Cardown(grab_table_down_x,grab_table_down_y,grab_table_down_z,grab_table_down_r,error)
        time.sleep(9)
        # move_change(0.25,-0.15)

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
        time.sleep(3)
        move_turn_start(0.3,11)
        CalibrateAngular(-yaw)
        pose_pub(x,y,z,w)
        # CalibrateLinear(0.6)##前进0.2m
        move(shelf_position[0],shelf_position[1],shelf_position[2],shelf_position[3])##货架点
        pose_pub(x,y,z,w)
        set_zero()##机械臂归零
        CalibrateAngular(-90-yaw)##校准
        CalibrateLinear(0.4)##前进0.3m
        grab_and_set_first(error_box_1)#无效邮件第一次放置
        grab_and_set_sencond(error_box_2)#无效邮箱第二次放置
        # #####

def start_to_error():
        grab_error_mb(0.55,3.66,-0.658,1,0)#第三波抓取
        move_turn_right(0.2,6)
        move(1.30,0.247,0,1)#放置区第一个回收箱附件坐标
        CalibrateAngular(90-yaw)###头转到回收箱
        set_error_mb()####放置快递
        move_turn(-0.1,-10)###头朝货架
        time.sleep(.1)
        move_turn_right(0.3,-6)###调整薇姿
        pose_pub(x,y,z,w)
        time.sleep(1)
        move(3.35,-0.36,0,1)##货架点
        CalibrateAngular(-90-yaw)##校准
        

def start_to_last():
        CalibrateAngular(-yaw)##校准
        grab_to_last(0.66)

def move_turn(vx,vz):
    rate = rospy.Rate(100)   # 10Hz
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

def move_turn_start(vx,vz):
    rate = rospy.Rate(100)   # 10Hz
    while not rospy.is_shutdown():
        pub_vel(vx,vz)
        if(yaw/57.3>0.78):
                        pub_vel(0,0)
                        print("stop")
                        break
        rate.sleep()

def move_turn_right(vx,vz):
    rate = rospy.Rate(5)   # 10Hz
    while not rospy.is_shutdown():
        pub_vel(vx,vz)
        if(yaw/57.3<-0.7):
                        pub_vel(0,0)
                        print("stop")
                        break
        rate.sleep()

def tag_position_change(dis,vx):
    rate = rospy.Rate(10)   # 2Hz
    while not rospy.is_shutdown():
        
        if tag_to_camera_y>dis:
                pub_vel(-vx,0)
                rospy.loginfo("距离快递柜位置%f",tag_to_camera_y)
        elif tag_to_camera_y<=dis:
                        pub_vel(0,0)
                        rospy.loginfo("定位结束")      
                        break 
        rate.sleep()

def thefrist():
        time.sleep(1)
        move(0.176,0.607,0.375,0.926)
        time.sleep(0.5)
        move( 0.687,1.170,0.427,0.904)
        time.sleep(0.5)
        move( 0.624,1.101,-0.727,0.68)
        time.sleep(5)
        PTP_client(1,0.687,-165.25,-49.142,1.610)
        time.sleep(0.5)
        check_tag_id(1,2,tag_id)
        while not tag_id[0]:
                print(tag_id)
                pass
        print(111)
        Grab111(id_xpos_error,-140, grab_action_one_z, grab_action_one_r,1)
        Grabout(id_xpos_error,-140, grab_action_two_z, grab_action_two_r,1)
        print("抓取已完成")
        time.sleep(5)


Address_dict = {
    1:[1.355, 1.110, 0.0025, 0.999],
    2:[2.044, 1.087, 0.0638, 0.997],
    3:[0.051, 1.14, -0.720, 0.693],
    4:[0.037, 0.595, -0.71, 0.702],
    'lose_efficacy':[-0.047, -0.069, 0.090, 0.995],#垃圾箱
    5:[0.155, -0.638, -0.665, 0.746],
    6:[0.216, -1.329, -0.699, 0.714],
    8:[0.95, -1.190, 0.998, -0.06],
    7:[1.73, -1.05, 0.996, -0.08],
}        
enable = -1
address_list = []
ea = 0

def address(msg):
        if ea:
                Address_write_Success(1)
                address_list.append(msg.data)
                rospy.loginfo(address_list)

#flag value = 1 or 0 
def Address_write_Success(flag):
        global enable,ea
        enable = flag
        ea = 1
def Box_Address_default():
        global ea
        ea = 0
        if enable == 0:
                address_list.append('lose_efficacy')

def Address_NULL():
        global ea
        if enable == 0:
                address_list.append('NULL')
        ea = 0
def Address_default_write():
        address_default_queue = ['zhejiang','sichuan','hunan','guangdong','anhui','fujian','jiangsu','henan']
        for item in range(0,8):
            if address_list[item]=='NULL':
                for i in address_default_queue:
                    if i not in address_list:
                        address_list[item] = i
        task_pub.publish("finish")
        task_pub.unregister()

#地址和坐标映射
def Address_coordinate_mapping():
        for i in range(1,9):
                Address_dict[address_list[i-1]] = Address_dict.pop(i)

def Box_coordinate():
        temp=address_list[0]
        address_list[0]=address_list[1]
        address_list[1]=temp

#清空地址列表信息，重新使用列表
def Clean_list():
        global address_list
        address_list = []  

def Simulate_Process():
    #开始地址识别()
    #-------------------------------------------
    #第一次位置
    Address_write_Success(0)
    #到点识别
    Address_NULL()

    #第二次位置
    Address_write_Success(0)
    #到点识别
    Address_NULL()

    #...重复八次
    Address_default_write()
    Address_coordinate_mapping()
    Clean_list()
    #---------------------------------------------
    ###快递盒识别

    #第一轮
    Address_write_Success(0)
    #识别
    Box_Address_default()
    #grab()
    Address_write_Success(0)
    #识别
    Box_Address_default()
    #grab()
    Box_coordinate()
    Clean_list()

    #快递盒投掷.....

    #第二轮
    Address_write_Success(0)
    #识别
    Box_Address_default()
    #grab()
    Address_write_Success(0)
    #识别
    Box_Address_default()
    #grab()
    Box_coordinate()
    Clean_list()

    #快递盒投掷.....

    #重复10次..........

if __name__ == '__main__':
        PTP_client(1,260,0,110.655,1.610)
        tag_id = [0]
        rospy.init_node("text")
        sub = rospy.Subscriber("/address",String,address)
        sonar0 = rospy.Subscriber("sonar0",Range,sonar0_data,queue_size=10)
        sonar1 = rospy.Subscriber("sonar1",Range,sonar1_data,queue_size=10)
        amcl_pose = rospy.Subscriber('amcl_pose',PoseWithCovarianceStamped,PoseCallBack,queue_size=10)
        imu_angle = rospy.Subscriber('imu_angle',Float32,YawCallback,queue_size=1)
        tag_detections = rospy.Subscriber("/tag_detections",AprilTagDetectionArray,Domsg,queue_size=10)
        initial_pose_pub = rospy.Publisher('initialpose', PoseWithCovarianceStamped, queue_size=1)
        move_base=actionlib.SimpleActionClient('move_base',MoveBaseAction)
        task_pub = rospy.Publisher("first_step_over",String,queue_size=1) #用于第一阶段任务状态发送
        #等待MoveBaseAction server启动
        rospy.wait_for_service('/move_base/clear_costmaps')  # 确保服务可用        
        rospy.wait_for_service('DobotServer/SetHOMECmd')

        move_base.wait_for_server(rospy.Duration(30))


        Address_write_Success(0)
        rospy.sleep(5)
        Address_NULL()
        print(address_list)
        Address_write_Success(0)
        rospy.sleep(5)
        Address_NULL()
        print(address_list)
        Address_write_Success(0)
        rospy.sleep(5)
        Address_NULL()
        print(address_list)
        Address_write_Success(0)
        rospy.sleep(5)
        Address_NULL()
        print(address_list)
        Address_write_Success(0)
        rospy.sleep(5)
        Address_NULL()
        print(address_list)
        Address_write_Success(0)
        rospy.sleep(5)
        Address_NULL()
        print(address_list)
        Address_write_Success(0)
        rospy.sleep(5)
        Address_NULL()
        print(address_list)
        Address_write_Success(0)
        rospy.sleep(5)
        Address_NULL()
        print(address_list)
        Address_default_write()
        print(address_list)
        Address_coordinate_mapping()
        Clean_list()
        
        pose_pub(0.01,0.0457,0.006,0.999)#定位
        time.sleep(2)
        #辅助位置
        move (0.441,0.731,  0.389,  0.921)
        time.sleep(2)
        
        #1
        Address_write_Success(0)
        rospy.sleep(5)
        Box_Address_default()
        print(address_list)
        #2
        time.sleep(2)
        Address_write_Success(0)
        rospy.sleep(5)
        print(address_list)
        Box_Address_default()
        
        Box_coordinate()
        move(*Address_dict[address_list[0]])
        time.sleep(2)
        move(*Address_dict[address_list[1]])
        ##########################################之前的代码
        # pose_pub(0.01,0.0457,0.006,0.999)#定位
        # time.sleep(2)
        # #辅助位置
        # move (0.441,0.731,  0.389,  0.921)
        # time.sleep(2)


        # #从实验室门口进为参考系，顺时针标记1~9
        # #888888888888
        
        # move (1.355,1.110, 0.0025,  0.999)
        # Address_write_Success(0)
        # time.sleep(2)
        # #放下
        # PTP_client(1,260,0,-80.655,1.610)
        # time.sleep(4)
        # Address_NULL()
        # #抬起
        # # PTP_client(1,260,0,110.655,1.610)


        # #99999999999
        
        # move (2.044, 1.087, 0.0638, 0.997)
        # Address_write_Success(0)
        # time.sleep(2)
        # #放下
        # PTP_client(1,260,0,-80.655,1.610)
        # time.sleep(4)
        # Address_NULL()
        # #抬起
        # # PTP_client(1,260,0,110.655,1.610)
        # #辅助定位
        # move(1.789,1.11,0.99,0.07)
        # time.sleep(1)

        # #7777777777
        
        # move (0.051,1.14, -0.720, 0.693)
        # Address_write_Success(0)
        # time.sleep(2)
        # #放下
        # PTP_client(1,260,0,-80.655,1.610)
        # time.sleep(4)
        # Address_NULL()
        # #抬起
        # # PTP_client(1,260,0,110.655,1.610)
        
        
        # #66666666666
        
        # move (0.037,0.595,-0.71, 0.702)
        # Address_write_Success(0)
        # time.sleep(2)
        # #放下
        # PTP_client(1,260,0,-80.655,1.610)
        # time.sleep(4)
        # Address_NULL()
        # #抬起
        # # PTP_client(1,260,0,110.655,1.610)
        
        
        # #4444444444444
        
        # move (0.155, -0.638, -0.665, 0.746)
        # Address_write_Success(0)
        # time.sleep(2)
        # #放下
        # PTP_client(1,260,0,-80.655,1.610)
        # time.sleep(4)
        # Address_NULL()
        # #抬起
        # # PTP_client(1,260,0,110.655,1.610)
        
        
        # #33333333333333
        
        # move (0.216,-1.329, -0.699, 0.714)
        # Address_write_Success(0)
        # time.sleep(2)
        # #放下
        # PTP_client(1,260,0,-80.655,1.610)
        # time.sleep(4)
        # Address_NULL()
        # #抬起
        # PTP_client(1,260,0,110.655,1.610)
        # #辅助定位
        # move(-0.692,0.7210,-0.692,0.7210)
        
        # #11111111111
        
        # move (1.73,-1.05, 0.996, -0.08)
        # Address_write_Success(0)
        # time.sleep(2)
        # #放下
        # PTP_client(1,260,0,-80.655,1.610)
        # time.sleep(4)
        # Address_NULL()
        # # #抬起
        # # PTP_client(1,260,0,110.655,1.610)

        # #222222222222
        
        # move (0.95,-1.190, 0.998,-0.06)
        # Address_write_Success(0)
        # time.sleep(2)
        # #放下
        # PTP_client(1,260,0,-80.655,1.610)
        # time.sleep(4)
        # Address_NULL()
        # #抬起  
        # # PTP_client(1,260,0,110.655,1.610)

        # Address_default_write()
        # Address_coordinate_mapping()
        # Clean_list()
        # print(address_list)
























        # 下面是导航到快递柜无问题版
        # time.sleep(3)
        # move(0.729,1.429,-0.708,0.705)
        # time.sleep(1)
        # pose_pub(0.729,1.429,-0.708,0.705)#定位
        

