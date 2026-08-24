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
tag_dict = {}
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

def Domsgone(msg):
    """更新后的回调函数，记录所有检测到的二维码信息"""
    global tag_dict
    tag_dict.clear()
    if msg.detections:
        for detection in msg.detections:
            tag_id = detection.id[0]
            x = detection.pose.pose.pose.position.x
            y = detection.pose.pose.pose.position.z  # 注意坐标系可能需要调整
            z = detection.pose.pose.pose.position.y
            tag_dict[tag_id] = (x, y, z)
            
        rospy.loginfo("当前检测到的二维码：")
        for tid, pos in tag_dict.items():
            rospy.loginfo("ID[%d] → X:%.3fm Y:%.3fm Z:%.3fm", 
                         tid, pos[0], pos[1], pos[2])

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
                id_xpos_error = tag_to_camera_x*1000
                id_ypos_error = -tag_to_camera_y*1000-240
                if(id_xpos_error>=0):
                        id_xpos_error = -id_xpos_error-20
                if(-50<id_xpos_error<0):
                        id_xpos_error = id_xpos_error-40
                if(id_xpos_error<=-50):
                        id_xpos_error = id_xpos_error+20        
                if(id_ypos_error<-280):
                        id_ypos_error = -280        
                rospy.loginfo("需要转到的位置x:%.2fy:%.2f,原始坐标%.2f",id_xpos_error,id_ypos_error,tag_to_camera_x)

        if(tag_id[0]==id_right):
                rospy.loginfo("定位码错误,矫正机械臂x偏移量")
                bag_x = tag_to_camera_x-0.07##快递相对相机的X坐标
                id_xpos_error = (tag_to_camera_x+0.07)*1000
                print(id_xpos_error)
                if id_xpos_error > 130:
                       id_xpos_error = 130
                id_ypos_error = -tag_to_camera_y*1000-190
                if(id_ypos_error<-165):
                        id_ypos_error = -165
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

# def tag_position_change(dis,vx):
#     rate = rospy.Rate(10)   # 2Hz
#     while not rospy.is_shutdown():
        
#         if tag_to_camera_y>dis:
#                 pub_vel(-vx,0)
#                 rospy.loginfo("距离快递柜位置%f",tag_to_camera_y)
#         elif tag_to_camera_y<=dis:
#                         pub_vel(0,0)
#                         rospy.loginfo("定位结束")      
#                         break 
#         rate.sleep()
def tag_position_change(target_id, target_y, vx, 
                       target_x=0.015, 
                       kp_angular=0.5,
                       threshold_y=0.02,
                       threshold_x=0.02,
                       timeout=30):
    """
    改进版定位函数，支持指定目标二维码ID
    :param target_id: 需要追踪的二维码ID
    :param timeout: 超时时间（秒）
    """
    rate = rospy.Rate(10)
    start_time = rospy.get_time()
    
    while not rospy.is_shutdown() and (rospy.get_time() - start_time < timeout):
        # 检查目标ID是否存在
        if target_id not in tag_dict:
            rospy.logwarn("未检测到目标二维码ID[%d]，持续搜索中...", target_id)
            pub_vel(0, 0)  # 停止运动等待目标出现
            rate.sleep()
            continue
            
        # 获取当前目标二维码的位置
        current_x, current_y, _ = tag_dict[target_id]
        
        # Y轴处理
        if current_y > target_y + threshold_y:
            cmd_vx = -vx  # 需要后退
        elif current_y < target_y - threshold_y:
            cmd_vx = vx   # 需要前进
        else:
            cmd_vx = 0    # Y轴到位
            
        # X轴处理（比例控制）
        dx_error = target_x - current_x
        cmd_vz = kp_angular * dx_error
        
        # 发布速度指令
        pub_vel(cmd_vx, cmd_vz)
        
        # 检查是否达到目标
        if (abs(current_y - target_y) < threshold_y and 
            abs(dx_error) < threshold_x):
            pub_vel(0, 0)
            rospy.loginfo("定位完成！目标ID[%d] 位置误差 x:%.3f y:%.3f", 
                        target_id, dx_error, current_y-target_y)
            return True

        rate.sleep()
    
    # 超时处理
    pub_vel(0, 0)
    rospy.logerr("定位超时！未找到目标ID[%d]", target_id)
    return False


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
        

address_list = []
def address(msg):
        address_list.append(msg.data)
        rospy.loginfo(address_list)

if __name__ == '__main__':
        # PTP_client(1,260,0,110.655,1.610)
        tag_id = [0]
        rospy.init_node("text")
        sub = rospy.Subscriber("/address",String,address)
        sonar0 = rospy.Subscriber("sonar0",Range,sonar0_data,queue_size=10)
        sonar1 = rospy.Subscriber("sonar1",Range,sonar1_data,queue_size=10)
        amcl_pose = rospy.Subscriber('amcl_pose',PoseWithCovarianceStamped,PoseCallBack,queue_size=10)
        imu_angle = rospy.Subscriber('imu_angle',Float32,YawCallback,queue_size=1)
        tag_detections = rospy.Subscriber("/tag_detections",AprilTagDetectionArray,Domsgone,queue_size=10)
        tag_detections = rospy.Subscriber("/tag_detections",AprilTagDetectionArray,Domsg,queue_size=10)
        initial_pose_pub = rospy.Publisher('initialpose', PoseWithCovarianceStamped, queue_size=1)
        move_base=actionlib.SimpleActionClient('move_base',MoveBaseAction)
        #等待MoveBaseAction server启动
        rospy.wait_for_service('/move_base/clear_costmaps')  # 确保服务可用        
        rospy.wait_for_service('DobotServer/SetHOMECmd')

        move_base.wait_for_server(rospy.Duration(30))
        pose_pub(0.01,0.0457,0.006,0.999)#定位
        time.sleep(5)
        # move(0.68, 0.92,0.036, 0.99)
        # move(0.607, 0.715,-0.694, 0.719)#18
        move(0.652,1.226,-0.698, 0.715)#4
        time.sleep(1)
        # CalibrateAngular(-yaw)
        PTP_client(1,0.3014,-163.106, -23.373,1)
        time.sleep(1)
        CalibrateAngular(-90-yaw)
        time.sleep(1)
        tag_position_change(target_id=4, target_y=0.060, vx=0.1,kp_angular=0.7)
        time.sleep(1)
        # CalibrateAngular(90-yaw)
        time.sleep(1)
        while not tag_id[0]:
                print(tag_id)
                pass
        check_tag_id(4,8,tag_id)
        rospy.sleep(1)
        Grab111(id_xpos_error,id_ypos_error, grab_action_one_z, grab_action_one_r,1)
        rospy.sleep(4)
        Grabout(id_xpos_error,id_ypos_error, grab_action_two_z, grab_action_two_r,1)
        rospy.sleep(1)

