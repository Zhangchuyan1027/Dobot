#!/usr/bin/env python
#-*- conding:utf-8 -*-

import rospy
import time
from dobot.srv import SetPTPCmd

if __name__ == "__main__":
    x = 0
    y = 150
    z = -30
    r = 100 
    rospy.init_node('PTP_Dobot')
    rospy.wait_for_service('DobotServer/SetPTPCmd')
    try:
        PTP_client = rospy.ServiceProxy('DobotServer/SetPTPCmd',SetPTPCmd)
	while True:
	    response1 = PTP_client(1, -6.54, -277.71, -88.14, -91.34)
        # # response = PTP_client(1, 8.59, -290.66, -91.30, -88.30)
	    # time.sleep(2)
        response2 = PTP_client(1, -6.54, -298.71, -88.14, -91.34)
        time.sleep(2)
        print("publish ok,new_y is:", r)
    except rospy.ServiceException, e:
        print "Service call failed: %s"%e
