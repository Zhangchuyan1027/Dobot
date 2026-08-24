#!/usr/bin/env python
# encoding:utf-8

import rospy,time,math
from geometry_msgs.msg import Twist		
from std_msgs.msg import *
from sensor_msgs.msg import Range
from config import *
from math import radians, copysign
from nav1 import *
from math import pi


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

def pub_vel(vx,vz):
    pub_vel = rospy.Publisher('/cmd_vel',Twist,queue_size=10)
    twist = Twist()
    twist.linear.x = vx
    twist.angular.z = vz

    pub_vel.publish(twist)

def YawCallback(msg):
    global yaw
    yaw = msg.data*57.3



def move_turn(vx,vz):
    rate = rospy.Rate(10)   # 10Hz
    while not rospy.is_shutdown():
        pub_vel(vx,vz)
        if(yaw/57.3<-0.6):
            pub_vel(0,0)
            print("stop")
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

def move_turn_start(vx,vz):
    rate = rospy.Rate(10)   # 10Hz
    while not rospy.is_shutdown():
        pub_vel(vx,vz)
        if(yaw/57.3>0.6):
                        pub_vel(0,0)
                        print("stop")
                        break
        rate.sleep()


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
                        if(dis_left>dis):
                                pub_vel(0,0)
                                break
                        rate.sleep()


if __name__ == '__main__':
    rospy.init_node("pub_cmd")
    sonar0 = rospy.Subscriber("sonar0",Range,sonar0_data,queue_size=100)
    sonar1 = rospy.Subscriber("sonar1",Range,sonar1_data,queue_size=100)
    rospy.Subscriber('imu_angle',Float32,YawCallback,queue_size=10)

    rate = rospy.Rate(10)   # 10Hz
    Set_PTPCommonParams(50,50)
    rospy.spin()
    # time.sleep(2)
    # start_time = time.time()
    # # move_back(-0.08,-6)
    # move_change(0.05,0.1)
    # end_time = time.time()

    # run_time = end_time - start_time
    # print(run_time)

    

    # move_turn_start(0.4,11)
    # time.sleep(.1)
    # move_turn(0.3,-8)


