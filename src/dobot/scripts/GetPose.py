#!/usr/bin/env python
# encoding: utf-8

import rospy
from dobot.srv import GetPose, GetPoseResponse  # 确保这是正确的服务类型
# 从 geometry_msgs.msg 导入 Pose 是不必要的，除非服务响应中确实包含 Pose 类型
# 但由于你的服务响应看起来不同，所以我们不需要导入它

# 假设这是 GetPoseResponse 的实际结构（你需要根据你的服务定义来确认）
# class GetPoseResponse:
#     def __init__(self, result, x, y, z, r, jointAngle):
#         self.result = result
#         self.x = x
#         self.y = y
#         self.z = z
#         self.r = r
#         self.jointAngle = jointAngle
# 注意：上面的类定义仅用于说明目的，实际使用时你应该不需要自己定义它，因为 ROS 会为你生成

if __name__ == "__main__":
    rospy.init_node('testDobot', anonymous=True)
    rospy.wait_for_service('DobotServer/GetPose')
    try:
        client = rospy.ServiceProxy('DobotServer/GetPose', GetPose)
        resp = client()  # 调用服务
        
        # 打印响应信息
        print("Response received:")
        print("Result:", resp.result)
        print("Position X:", resp.x)
        print("Position Y:", resp.y)
        print("Position Z:", resp.z)
        print("Rotation (r?):", resp.r)  # 不清楚 r 的具体含义，可能是旋转角度或其他
        print("Joint Angles:", resp.jointAngle)  # 这将是一个浮点数列表
    except rospy.ServiceException as e:
        print("Service call failed: %s" % e)