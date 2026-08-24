#! /usr/bin/env python
# -*- coding: UTF-8 -*-

import rospy
from std_msgs.msg import Int32
from dashgo_nav.srv import *

if __name__ == "__main__":
    #2.初始化 ROS 节点:命名(唯一)
    rospy.init_node("talker_p")
    #3.实例化 发布者 对象
    client = rospy.ServiceProxy("ServoAngle",servo)
    #4.组织被发布的数据，并编写逻辑发布数据
    client.wait_for_service()
    req = servoRequest()
    req.angle = 50

    resp = client.call(req)
        # pub.publish(msg)
        # rate.sleep()

