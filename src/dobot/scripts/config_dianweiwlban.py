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


start_position=[-0.008,-0.134,0,1]####初始点####
shelf_position=[3.615,-0.900,-0.685,1]###货架点位

Lshelf_postion = [3.932,-0.2703,0.998,1]###左侧第一波定位点6
Lshelf_postion_next = [3.903,-0.4725,0.998,1]###左侧第二波定位点7
Lshelf_postion_last = [3.907,-0.5708,0.9996,1]###左侧第三波定位点8
Lshelf_postion_end = [3.933,-0.68433,0.9997,1]###左侧第四波定位点9

error_box_1 = 0.18###无效邮箱第一次倒车距离
error_box_2 = 0.2###无效邮箱第二次倒车距离
error_box_3 = 0.35###第三波抓取倒车距离 
error_box_4 = 0.42###第三波抓取倒车距离

onetwo_position= [3.7018,-0.8329,0.7677,0.640]###第一二波抓取完毕后定位点
three_position= [3.66,0.065,1,0]###第三波抓取完毕后定位点
four_position= [3.66,0.26,1,0]###第四波抓取完毕后定位点
end_position = [4.08,0.4,1,0]

mb_position = [2.078,0.469,0.93,0.36] #放置区邮箱坐标点
mb_position_end = [1.2,0.62,1,0] #放置区邮箱坐标点