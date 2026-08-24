#!/usr/bin/env python
# encoding:utf-8

import rospy
from geometry_msgs.msg import Twist, Quaternion
from nav_msgs.msg import Odometry
import tf
from math import radians, copysign
import PyKDL
from math import pi
import math, time
from check_angular_imu import *
from check_linear_imu import *
from sensor_msgs.msg import Range
from control1 import *
from nav1 import *
from apriltag_ros.msg import *
from pid import *
from config import *

# -------------------------- 新增数据集录制模块 --------------------------
import logging
from dataclasses import dataclass
from lerobot.common.datasets.lerobot_dataset import LeRobotDataset
from lerobot.common.robot_devices.control_utils import (
    control_loop,
    init_keyboard_listener,
    record_episode,
    reset_environment,
    stop_recording,
    warmup_record
)

# 数据集配置类
@dataclass
class RecordConfig:
    repo_id = "/home/eaibot/ws/src/dataest"  # 修改为指定的保存路径
    fps = 30                                # 录制帧率
    num_episodes = 10                       # 录制集数
    warmup_time_s = 2                       # 准备时间（秒）
    episode_time_s = 30                     # 单集时长（秒）
    reset_time_s = 10                       # 环境重置时间（秒）
    push_to_hub = False                    # 是否上传HuggingFace Hub
    display_cameras = True                # 显示摄像头画面

# 机器人控制类（适配原有机械臂）
class DobotRobot:
    def __init__(self):
        self.cameras = {}  # 可根据需要添加摄像头
        self.is_connected = False

    def connect(self):
        # 原有机械臂连接逻辑
        rospy.wait_for_service('DobotServer/SetHOMECmd')
        rospy.wait_for_service('DobotServer/SetPTPCommonParams')
        self.is_connected = True

    def send_action(self, action):
        # 将动作指令发送给机械臂
        Grab(action[0], action[1], grab_action_one_z, grab_action_one_r)

# -------------------------- 原有逻辑修改 --------------------------
def Domsg(msg):
    global tag_to_camera_x, tag_to_camera_y
    if msg.detections == []:
        tag_to_camera_y = 0
    else:
        tag_to_camera_x = msg.detections[0].pose.pose.pose.position.x
        tag_to_camera_z = msg.detections[0].pose.pose.pose.position.y
        tag_to_camera_y = msg.detections[0].pose.pose.pose.position.z
        tag_id[0] = msg.detections[0].id[0]
        rospy.loginfo("原始坐标 %.4f, %.4f, %.4f", tag_to_camera_x, tag_to_camera_z, tag_to_camera_y)

def check_tag_id(id_left, id_right, tag_id):
    global id_xpos_error, id_ypos_error
    if tag_id[0] == id_left:
        id_xpos_error = -tag_to_camera_x*1000-50.85-30
        id_ypos_error = -tag_to_camera_y*1000+40
    elif tag_id[0] == id_right:
        id_xpos_error = -(tag_to_camera_x - 0.13) * 1000
        id_ypos_error = -tag_to_camera_y * 1000 - 70

# -------------------------- 数据集录制逻辑 --------------------------
def record_dataset(robot, cfg):
    # 初始化数据集
    dataset = LeRobotDataset.create(
        cfg.repo_id,
        cfg.fps,
        robot=robot,
        use_videos=True
    )

    # 键盘监听
    listener, events = init_keyboard_listener()

    # 准备阶段
    warmup_record(robot, events, True, cfg.warmup_time_s, cfg.display_cameras, cfg.fps)

    # 主录制循环
    recorded_episodes = 0
    while recorded_episodes < cfg.num_episodes:
        # 单集录制
        record_episode(
            dataset=dataset,
            robot=robot,
            events=events,
            episode_time_s=cfg.episode_time_s,
            display_cameras=cfg.display_cameras,
            fps=cfg.fps
        )

        # 环境重置
        if not events["stop_recording"]:
            reset_environment(robot, events, cfg.reset_time_s)

        # 保存数据集
        dataset.save_episode("抓取乐高块放入收纳盒")
        recorded_episodes += 1

    # 结束处理
    if cfg.push_to_hub:
        dataset.push_to_hub()
    return dataset

# -------------------------- 主执行逻辑 --------------------------
if __name__ == '__main__':
    PTP_client(1,0.687,-165.25,-49.142,1.610)
    # 原有初始化逻辑
    tag_id = [0]
    rospy.init_node("dobot_control")
    tag_detections = rospy.Subscriber("/tag_detections", AprilTagDetectionArray, Domsg, queue_size=1000)

    # 等待机械臂服务
    Set_PTPCommonParams(100, 200)

    # 等待定位标签
    while not tag_id[0]:
        time.sleep(0.1)

    # 执行原有控制逻辑
    check_tag_id(1, 17, tag_id)

    # -------------------------- 新增录制逻辑 --------------------------
    # 初始化机器人
    robot = DobotRobot()
    robot.connect()

    # 配置录制参数
    record_cfg = RecordConfig()
    record_cfg.repo_id = "/home/eaibot/ws/src/dataest"
    record_cfg.num_episodes = 10
    record_cfg.push_to_hub = True

    # 开始录制
    try:
        dataset = record_dataset(robot, record_cfg)
        rospy.loginfo("数据集录制完成，保存到：%s", record_cfg.repo_id)
    except Exception as e:
        rospy.logerr("录制失败：%s", str(e))
    finally:
        robot.disconnect()