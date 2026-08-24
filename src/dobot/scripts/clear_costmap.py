#!/usr/bin/env python
#coding:utf-8

import rospy
from std_srvs.srv import Empty


def clear_costmaps():
    try:
        # 创建一个服务代理并调用它
        clear_costmaps_service = rospy.ServiceProxy('/move_base/clear_costmaps', Empty)
        response = clear_costmaps_service()
        print("成功调用了 move_base/clear_costmaps 服务。")
    except rospy.ServiceException as e:
        print("调用 move_base/clear_costmaps 服务时出错: %s" % e)

if __name__ == "__main__":
    rospy.init_node('clear_costmaps_client', anonymous=True)  # 初始化一个名为 "clear_costmaps_client" 的节点
    rospy.wait_for_service('/move_base/clear_costmaps')  # 确保服务可用
    clear_costmaps()

