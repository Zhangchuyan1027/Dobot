#! /usr/bin/env python3
# -*- coding: UTF-8 -*-

import cv2 as cv
import numpy as np
import math
import json


'''将像素坐标转换为世界坐标'''
def transform(x):
    x = int((x-320)/3.35)
    return x



'''若干个二维码解析,得到二维码的中心像素坐标'''
def detectQR(src_image):
    central_x = []
    central_y = []
    i = -1
    # 实例化
    qrcoder = cv.QRCodeDetector()
    result = np.copy(src_image)
    # qr检测并解码
    flag, codeinfo, points, straight_qrcode = qrcoder.detectAndDecodeMulti(src_image)
    if codeinfo == ('',):
        # cv.imshow("result", result)
        return 0,0,0
    
    # print("11",codeinfo,"22")
    
    if type(points) != type(None):
        points = [np.int32(points)]
        # print("points: ",points, type(points))
        # 绘制qr的检测结果
        cv.drawContours(result, points[0], -1, (0, 0, 255), 5)
        
        for pp in points[0]:
            for p in points:
                i += 1

                up_left_x = p[i][0][0]
                up_left_y = p[i][0][1]
                
                up_right_x= p[i][1][0]
                up_right_y = p[i][1][1]
                
                down_right_x = p[i][2][0]
                down_right_y = p[i][2][1]
                
                down_left_x = p[i][3][0]
                down_left_y = p[i][3][1]


                # print('差值：',up_right_x-up_left_x)
                
                # 计算中心坐标
                central_x.append(int(((up_left_x + down_right_x)/2 + (up_right_x + down_left_x)/2)/2))
                central_y.append(int(((up_left_y + down_right_y)/2 + (up_right_y + down_left_y)/2)/2))
                
                # 过滤无效数据
                flag = is_right(central_x[i], central_y[i], up_left_x,up_left_y,up_right_x,up_right_y, down_right_x, down_right_y, down_left_x, down_left_y)
                if(flag == 0):
                    # cv.imshow("result", result)
                    return 0,0,0
                
                # print(central_x[i],',',central_y[i],'\n')
                # print(p)
                # 打印解码结果
                # print("qrcode :", codeinfo)

                cv.circle(result,(central_x[i],central_y[i]), 5, (0,0,255), -1)
                # cv.imshow("result", result)
        # 画圆心
        # central_circle(result,central_x,central_y,i)
        return central_x,central_y,codeinfo
    # cv.imshow("result", result)
    return 0,0,0





# 将JSON格式转换为字典
def json_to_dic(data):
    dic = {}
    try:
        dic = json.loads(data)
        dic["address"] =  dic["address"][:dic["address"].find("省")]
        dic["mess"] = "1"
    except:
        dic["mess"] = "0"
    finally:
        return dic
    
# 判断是否为有效JSON信息
def is_json(data):
    info = ['','']
    dic = json_to_dic(data)
    flag = dic["mess"]
    info[0] = flag
    if flag == '1':
        info[1] = dic["address"]
    elif flag == '0':
        info[1] = "none"
    return info





'''滤波'''
# 计算两坐标之间的距离
def length(x1,y1,x2,y2):
    length = math.sqrt((x1 - x2)**2 + (y1 - y2)**2)
    return length
# 判断是否为有效数据

def is_right(central_x, central_y, up_left_x,up_left_y,up_right_x,up_right_y, down_right_x, down_right_y, down_left_x, down_left_y):
    if(central_x < 0 or central_y < 0):
        return 0
    # s1,s2为对角线长度
    s1 = length(up_left_x,up_left_y,down_right_x,down_right_y)
    s2 = length(up_right_x,up_right_y,down_left_x,down_left_y)
    rate  = min(s1,s2)/max(s1,s2)
    if(rate < 0.85):
        return 0
    return 1








'''若干个二维码解析'''
def Video_Show(videoName):
    # 保存坐标数据
    location = []
    '''将视频转化为灰度图的形式显示'''
    video = cv.VideoCapture(videoName)
    # 检查视频是否打开
    if not video.isOpened():
        print("Cannot open camera")
        exit()
    while True:
        # 逐帧捕获
        ret, img = video.read()
        # 如果正确读取帧，ret为True
        if not ret:
            print("Can't receive frame , Exiting ...")
            break
        frame = cv.resize(img, (640, 480))
        # 显示结果帧
        x,y,info = detectQR(frame)
        # print(frame.shape)
        if(x == 0 or y == 0 or info == 0):
            # print("nothing")
            pass
        else:
            # print('(',x,',',y,')')
            # print("info: ",info,)
            # print("(x,y)",type(x),type(y))
            # print("info",type(info))
            
            
            # 将得到的像素坐标转换为世界坐标
            world_location_x = transform(x[0])
            # 解析二维码的JSON信息
            for INFO in info:
                data = is_json(INFO)
                print(data[0],data[1],world_location_x)
            print("\n")


        if cv.waitKey(1) == 27:
            break
        # 完成所有操作后，释放捕获器
    video.release()
    cv.destroyAllWindows()
    return x,y,info


if __name__ == "__main__":
    x,y,info = Video_Show(0)
    
    
# ( [477, 145] , [173, 130] )
# info:  ('2431', '3124')
    
    
# rosrun dashgo_nav qrlocation.py








