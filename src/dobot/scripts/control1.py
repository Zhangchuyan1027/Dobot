#!/usr/bin/env python
# encoding:utf-8
import rospy
import time
from dobot.srv import SetPTPCmd,SetEndEffectorSuctionCup,SetEndEffectorParams,SetEndEffectorGripper
from std_msgs.msg import Int32
from dashgo_nav.srv import *
import time
rospy.wait_for_service('DobotServer/SetPTPCmd')
end_client = rospy.ServiceProxy('DobotServer/SetEndEffectorSuctionCup', SetEndEffectorSuctionCup)
gra_client = rospy.ServiceProxy("/DobotServer/SetEndEffectorParams", SetEndEffectorParams)
PTP_client = rospy.ServiceProxy('DobotServer/SetPTPCmd',SetPTPCmd)
''' 
###########################抓取坐标
x1=0
y1=-280
z1=-72
r1=0
###########################放置坐标
x2=0
y2=130
z2=0
r2=0

###########################车载物台上机械臂坐标
grab_table_up_x =  12.1598644257
grab_table_up_y = 200.671737671  ####189
grab_table_up_z = 44.2166595459
grab_table_up_r = 8.82319641113

grab_table_up_x1 = 0.650770783424
grab_table_up_y1 = 201.228057861  ####189
grab_table_up_z1 = -21.5613555908
grab_table_up_r1 = 12.1055450439
##########################车载物台下机械臂坐标

grab_table_down_x =  12.1598644257
grab_table_down_y =  200.671737671  ####189
grab_table_down_z = 44.2166595459
grab_table_down_r = 8.82319641113

##########################放置到快递箱机械臂坐标
grab_box_down_x = -10
grab_box_down_y = 303
grab_box_down_z = 7
grab_box_down_r = 15

##########################放置到快递箱左偏差坐标
set_leftmb_position = [-111,275,-19,34]
set_rightmb_position = [97,285,35,-77]

#########################放置到回收区的机械臂坐标


#########################准备进入第一层抓取姿态
grab_action_one_x = -3
grab_action_one_y = -277
grab_action_one_z = 27
grab_action_one_r = -90

#########################准备进入第二层抓取姿态
grab_action_two_x = -3
grab_action_two_y = -282
grab_action_two_z = -27
grab_action_two_r = -90

#########################扔到载物台坐标
grab_table_x = -3.74
grab_table_y = 137.39
grab_table_z = -21.13
grab_table_r = 91.49
'''
###########################抓取坐标
x1=0
y1=-280
z1=-72
r1=0
###########################放置坐标
x2=0
y2=130
z2=0
r2=0

###########################车载物台上机械臂坐标
grab_table_up_x = 0
grab_table_up_y = 190  ####189
grab_table_up_z = -20
grab_table_up_r = 88

##########################车载物台下机械臂坐标
grab_table_down_x = 0 
grab_table_down_y = 190 ####189
grab_table_down_z = -55
grab_table_down_r = 88

##########################放置到快递箱机械臂坐标
# grab_box_down_x = -12
# grab_box_down_y = 332
# grab_box_down_z = 39
# grab_box_down_r = 91

grab_box_down_x = 15
grab_box_down_y = 270
grab_box_down_z = -44
grab_box_down_r = 84

##########################放置到快递箱左偏差坐标
set_leftmb_position = [-114,305,33,108]
set_rightmb_position = [97,320,32,70]

#########################放置到回收区的机械臂坐标


#########################准备进入第一层抓取姿态
grab_action_one_x = 10
grab_action_one_y = -288
grab_action_one_z = 40  #40#12
grab_action_one_r =  0  #-91

#########################准备进入第二层抓取姿态
grab_action_two_x = 15
grab_action_two_y = -187
grab_action_two_z = -77
grab_action_two_r = -4

#########################扔到载物台坐标
grab_table_x = -3.74
grab_table_y = 137.39
grab_table_z = -21.13
grab_table_r = 91.49



def grab_wait_set(x,y,z,r):####抓完等待3s后放置
    rospy.loginfo("进入快递抓取")
    end_client(1, 0, True)
    PTP_client(1, x, y+80, z, r)
    PTP_client(1, x, y-10, z, r)
    PTP_client(1, x, y-10, z-18, r)
    end_client(1, 1, True)
    PTP_client(1, x, y+100, z, r)
    PTP_client(1, x+30, y+100, z, r)
    PTP_client(1, x-30, y+100, z, r)
    PTP_client(1, x, y+100, z, r)
    # time.sleep(3)
    print("ok")
    PTP_client(1, x, y-10, z, r)
    end_client(1, 0, True)
    PTP_client(1, x, y+80, z, r)
    print("end")

def grab_down(x,y,z,r):
    rospy.loginfo("完成")
    # end_client(1, 1, True)
    PTP_client(1, x, y, z, r)
    end_client(1, 1, True)
    PTP_client(1, 0, 168, 35, 0)
    end_client(0, 1, True)

def Grab_table(x,y,z,r,status):
    rospy.loginfo("进入快递抓取")
    # PTP_client(1,x,-168,z,r)
    # PTP_client(1,166,0,27,89)
    print(x,y,z,r)
    end_client(1, 1, True)
    PTP_client(1, x, y+45, z, r)
    PTP_client(1, x, y-10, z, r)
    PTP_client(1, x, y-10, z-18, r)
    end_client(0, 1, True)
    PTP_client(1, x, y-10, z-18, r)
    PTP_client(1, x, y+100, z, r)
    if(status==2):
        PTP_client(1, x, y+95, z+42, r)
    # elif(status==1):
    #     PTP_client(1, x, y+100, z, r)


def Place_Table_first(x,y,z,r):
    rospy.loginfo("第一个扔下去")
    end_client(1, 1, True)

    PTP_client(1, x, y, z, r)
    time.sleep(0.5)
    end_client(1, 0, True)
    
    # PTP_client(1, x, y, z+50, r)
    

    # time.sleep(3)
    # grip_angle(50)

def Place_Table_second(x,y,z,r):
    rospy.loginfo("第二个扔下去")
    PTP_client(1, x, y, z+10, r)
    time.sleep(0.5)
    end_client(1, 0, True)
    # PTP_client(1, x, y, z+50, r)
    # grip_angle(50)

    

def Grab_Carup(x,y,z,r,status):
    rospy.loginfo("进入第一个快递回收状态")
    PTP_client(1, x, y, z+20, r)
    end_client(1, 1, True)
    PTP_client(1, x, y, z-10, r)
    print(x, y, z-10, r)
    PTP_client(1, x, y, z+10, r)
    print(x, y, z+10, r)
    if status == 'mid':
        PTP_client(1,grab_box_down_x,grab_box_down_y,grab_box_down_z-60,grab_box_down_r)
        print(grab_box_down_x,grab_box_down_y,grab_box_down_z-60,grab_box_down_r)
    if status == 'left':
        PTP_client(1,set_leftmb_position[0],set_leftmb_position[1],set_leftmb_position[2],set_leftmb_position[3])
    if status == 'right':
        PTP_client(1,set_rightmb_position[0],set_rightmb_position[1],set_rightmb_position[2],set_rightmb_position[3])
    print(1)
    end_client(0, 1, True)
    PTP_client(1, x, y, z+40, r)

def Grab_Cardown(x,y,z,r,status):
    rospy.loginfo("进入第二个快递回收状态")
    PTP_client(1, x, y, z+20, r)
    end_client(1, 1, True)
    PTP_client(1, x, y, z-10, r)
    PTP_client(1, x, y, z+10, r)
    if status == 'mid':
        PTP_client(1,grab_box_down_x,grab_box_down_y,grab_box_down_z,grab_box_down_r)
    if status == 'left':
        PTP_client(1,set_leftmb_position[0],set_leftmb_position[1],set_leftmb_position[2],set_leftmb_position[3])
    if status == 'right':
        PTP_client(1,set_rightmb_position[0],set_rightmb_position[1],set_rightmb_position[2],set_rightmb_position[3])
    end_client(0, 1, True)
    PTP_client(1, x, y, z+60, r)

def Grab_Action_one(x,y,z,r):
     PTP_client(1,x,y,z,r)
     end_client(0, 1, True)

def Grab_box(x,y,z,r):
    # end_client(1,1,True)
    PTP_client(1,x,y,z,r)
    
    # PTP_client(1,x,y,z,r)

def Grab_box_down1(x,y,z,r):
    PTP_client(1,x,y,z,r)
    end_client(0,1,True)



def Grab(x,y,z,r,status):
    rospy.loginfo("进入快递抓取")
    print(x,y,z,r)
    PTP_client(1,7,208,-7,9)#中转
    PTP_client(1, x+10, y+100,z-27 , r)
    PTP_client(1, x, y ,z-5, r)
    # PTP_client(1, -5, -185, z, r)
    # PTP_client(1, x, y, z, r)
    end_client(1, 1, True)  #吸
    PTP_client(1, x, y, z-22, r) #下压y-5
    PTP_client(1, x, y, z-1, r)  #提
    PTP_client(1, x+10, y+100,z-30 , r)
    # PTP_client(1, 118, -145, z, r)
    # PTP_client(1, 168, -118, z, r)
    PTP_client(1, -5,199,4.6,189)
    end_client(0, 1, True)

def Grab111(x,y,z,r,status):
    rospy.loginfo("进入快递抓取")
    print(x,y,z,r)
    
    PTP_client(1,x,y+20, 45.373,1)
    PTP_client(1,x,y-15, 45.373,1)
    # PTP_client(1, x-25, y,z+12, r)
    # PTP_client(1, x-25, y-29,z+12, r)
    end_client(1, 1, True)  #吸
    PTP_client(1,x,y-15, -0.373,1)
    PTP_client(1,x,y-15, 45.373,1)
    PTP_client(1,x,y+110, 45.373,1)
    # PTP_client(1, x-25, y-25,z-12, r)
    # PTP_client(1, x-25, y-27 ,z+5, r)
    # PTP_client(1, x-25, y+84,z+5, r)
    PTP_client(1, -5,199,4.6,189)
    end_client(0, 1, True)

def Grabout(x,y,z,r,status):
    rospy.loginfo("进入快递抓取")
    print(x,y,z,r)
    PTP_client(1, 160.773, -132.12,-104.25 , r)
    PTP_client(1, -20.435, -167.99,-61.947 , r)
    # # PTP_client(1,-129.758,-240.484,-71.697,-39)
    # PTP_client(1, x, -267.151,z+5 , r)
    PTP_client(1, x, y+20,z+9 , r)
    PTP_client(1, x, y-10,z+9 , r)
    # PTP_client(1, x-20, -297.731 ,z+8, r)
    end_client(1, 1, True)  #吸
    # PTP_client(1, x-25, -275.858, z-14, r) #下压y-5
    PTP_client(1, x, y,z-10 , r)
    PTP_client(1, x, y,z+5 , r)
    PTP_client(1, x, y+110,z+10 , r)
    # PTP_client(1, x-25, -275.858, z-4, r)  #提
    # PTP_client(1, -17.435, -143.99,-1.947 , r)
    # # PTP_client(1, -20.435, -167.99,-61.947 , r)
    PTP_client(1, 160.773, -132.12,-104.25 , r)
    PTP_client(1, -5,199,4.6,189)
    end_client(0, 1, True)

def Graboutt(x,y,z,r,status):
    PTP_client(1,160,-122,-83,-39)
    # PTP_client(1, 168, -118, z, r)
    PTP_client(1, -5,199,4.6,189)
    end_client(0, 1, True)

def throw():
    print("扔快递")
    PTP_client(1,7,208,-7,9)
    PTP_client(1,12,193,-32,8)
    end_client(1,1,True)
    PTP_client(1,7,208,-9,9)
    # PTP_client(1,108,304,-17,-7)
    PTP_client(1,10,-288,40,0)
    end_client(0,1,True)
    PTP_client(1,7,208,-7,9)

    PTP_client(1,17,180,-63,5)#z190
    end_client(1,1,True)
    PTP_client(1,7,208,-25,9)
    PTP_client(1,10,-288,40,0)
    end_client(0,1,True)
    PTP_client(1,7,208,-7,9)




if __name__ == "__main__":
    rospy.init_node('PTP_Dobot')
    rospy.wait_for_service('DobotServer/SetPTPCmd')
    end_client = rospy.ServiceProxy('DobotServer/SetEndEffectorSuctionCup', SetEndEffectorSuctionCup)
    gra_client = rospy.ServiceProxy("/DobotServer/SetEndEffectorParams", SetEndEffectorParams)
    PTP_client = rospy.ServiceProxy('DobotServer/SetPTPCmd',SetPTPCmd)

    # rospy.wait_for_service('DobotServer/SetPTPCmd')
    # servo_client = rospy.ServiceProxy("ServoAngle",servo)
    # servo_client.wait_for_service()


    # x:(140,328)
    try:
        # Grab_first()
        # time.sleep(1)
        # Grab_second()
        # throw()
        # Place_Table_second(grab_table_up_x, grab_table_up_y, grab_table_up_z, grab_table_up_r)
        # time.sleep(1)

        # Grab_Carup(grab_table_up_x,grab_table_up_y,grab_table_up_z,grab_table_up_r,'mid')

        # Grab_Cardown(grab_table_down_x,grab_table_down_y,grab_table_down_z,grab_table_down_r,'mid')
        # PTP_client(1,250,0,0,0)
        PTP_client(1,200.33996636361573, -121.48650757090105,12,0)
        # PTP_client(1, grab_table_down_x, grab_table_down_y, grab_table_down_z, grab_table_down_r)
        # Place_Table_first(grab_table_down_x, grab_table_down_y, grab_table_down_z, grab_table_down_r)###放置第一个            # Grab_Carup(grab_table_up_x, grab_table_up_y, grab_table_up_z, grab_table_up_r)
            # grab_down(grab_box_down_x, grab_box_down_y, grab_box_down_z, grab_box_down_r)
            # Grab_Carup(grab_table_up_x,grab_table_up_y,grab_table_up_z,grab_table_up_r)
            # Grab_Cardown(grab_table_down_x,grab_table_down_y,grab_table_down_z,grab_table_down_r)
            # # Grab_table(grab_action_one_x, grab_action_one_y, grab_action_one_z, grab_action_one_r)
            # # Place_Table_first(grab_table_down_x, grab_table_down_y, grab_table_down_z, grab_table_down_r)

            # Grab_table(grab_action_two_x, grab_action_two_y, grab_action_two_z, grab_action_two_r)
        # Place_Table_first(grab_table_down_x, grab_table_down_y, grab_table_down_z, grab_table_down_r)

            # grab_down(grab_box_down_x, grab_box_down_y, grab_box_down_z, grab_box_down_r)
            # end_client(1,0,True)
            # gra_client(10,10,10,True)
            # Grab_Action_one(grab_action_one_x,grab_action_one_y,grab_action_one_z,grab_action_one_r)
            # Grab_box(x1,y1,z1,0)
            # Grab_box_down1(x2,y2,z2,0)
            # Grab_box(x1,y1,z1,0)
            
    except rospy.ServiceException, e:
        print "Service call failed: %s"%e

