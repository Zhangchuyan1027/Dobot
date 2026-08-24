#!/usr/bin/env python
# encoding:utf-8

id_xpos_error=0
id_ypos_error=0

tag_id = [1,2,3,4,5,6,7,8,9,10,
          11,12,13,14,15,16,17,18,19,20]

dis_left=0
dis_right=0
x = 0
y = 0
z = 0
w = 0
yaw = 0

tag_to_camera_x=0
tag_to_camera_y=0
tag_to_camera_z=0
tag_id=0

error = 0

set_flag = 'mid'


start_position=[0.0045,-0.015,0,1]####初始点####
shelf_position=[3.14,-0.41,-0.6,0.998]#[3.23,0.29,0.04,0.99]###货架点位

Lshelf_postion = [3.5,0.59,0,1]###左侧第一波定位点
Lshelf_postion_next = [3.5,0.4,0,1]###左侧第二波定位点
Lshelf_postion_last = [3.7,0.23,0,1]###左侧第三波定位点
Lshelf_postion_end = [3.6,0.38,0,1]###左侧第四波定位点

fuj_position = [2.12,0.66,1,0]
guangd_position = [0.82,0.58,0.83,0.54]
jiangs_position = [0.14,0.48,1,0]

error_box_1 = 0.18###无效邮箱第一次倒车距离
error_box_2 = 0.2###无效邮箱第二次倒车距离
error_box_3 = 0.35###第三波抓取倒车距离 
error_box_4 = 0.42###第三波抓取倒车距离

three_position= [3.93,0.751,1,0]###第三波抓取完毕后定位点
four_position= [3.66,0.26,1,0]###第四波抓取完毕后定位点
end_position = [4.08,0.4,1,0]

mb_position = [2.078,0.469,0.93,0.36] #放置区邮箱坐标点
mb_position_end = [1.2,0.62,1,0] #放置区邮箱坐标点