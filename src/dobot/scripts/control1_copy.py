#!/usr/bin/env python
#-*- conding:utf-8 -*-

import rospy
from dobot.srv import SetPTPCmd

if __name__ == "__main__":
    rospy.init_node('testDobot')
    rospy.wait_for_service('DobotServer/SetPTPCmd')
    try:
        client = rospy.ServiceProxy('DobotServer/SetPTPCmd',SetPTPCmd)
        response = client(1,-2.2,258,121,-10)
    except rospy.ServiceException, e:
        print "Service call failed: %s"%e
