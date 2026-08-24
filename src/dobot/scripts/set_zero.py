#!/usr/bin/env python
# encoding:utf-8

import rospy
from dobot.srv import SetHOMECmd

if __name__ == "__main__":
    rospy.init_node('testDobot')
    rospy.wait_for_service('DobotServer/SetHOMECmd')
    try:
        client = rospy.ServiceProxy('DobotServer/SetHOMECmd',SetHOMECmd)
        response = client()
    except rospy.ServiceException, e:
        print "Service call failed: %s"%e

