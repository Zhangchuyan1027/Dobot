#!/usr/bin/env python
# encoding: utf-8

import rospy
from dobot.srv import ClearAllAlarmsState  # 假设这是服务的类型名，您需要根据实际情况调整

if __name__ == "__main__":
    rospy.init_node('testDobot')
    # 确保服务可用
    rospy.wait_for_service('DobotServer/ClearAllAlarmsState')
    try:
        # 创建服务代理
        client = rospy.ServiceProxy('DobotServer/ClearAllAlarmsState', ClearAllAlarmsState)
        # 调用服务，这里假设服务不需要参数或只需要默认参数
        response = client()
        # 打印服务的响应（如果有的话）
        print("Alarms cleared, response:", response)
    except rospy.ServiceException as e:
        # 异常处理，打印错误信息
        print("Service call failed: %s" % e)