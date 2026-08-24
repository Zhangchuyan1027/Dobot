#! /usr/bin/env python
# -*- coding: UTF-8 -*-

import rospy
from std_msgs.msg import Int32

if __name__ == "__main__":
    #2.初始化 ROS 节点:命名(唯一)
    rospy.init_node("talker_p")
    #3.实例化 发布者 对象
    pub = rospy.Publisher("servo_angle",Int32,queue_size=1)
    #4.组织被发布的数据，并编写逻辑发布数据
    msg = Int32()  #创建 msg 对象
    rate = rospy.Rate(1)
    while not rospy.is_shutdown():

        msg.data = 90
        pub.publish(msg)
        rate.sleep()

