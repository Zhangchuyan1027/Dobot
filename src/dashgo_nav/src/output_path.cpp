#include <ros/ros.h>
#include "nav_msgs/Path.h"


ros::Publisher path;


// 计算垂距
double DistanceToLine(const geometry_msgs::Point& p1, const geometry_msgs::Point& p2, const geometry_msgs::Point& p3)
{
    double numerator = abs((p3.y - p2.y) * (p2.x - p1.x) - (p2.y - p1.y) * (p3.x - p2.x));
    double denominator = sqrt(pow(p3.y - p2.y, 2) + pow(p3.x - p2.x, 2));
    return numerator / denominator;
}

// 垂距限值法函数
nav_msgs::Path PerpendicularDistanceThreshold(const nav_msgs::Path& input_path, const double threshold)
{
    nav_msgs::Path output_path;
    int input_size = input_path.poses.size();

    if (input_size <= 2) {
        output_path = input_path;
        return output_path;
    }

    int index = 0; // 记录当前点在input_path中的索引
    output_path.poses.push_back(input_path.poses[index]); // 将第一个点添加到输出路径中
    output_path.header = input_path.header;

    for (int i = 1; i < input_size - 1; ++i) {
        double distance = DistanceToLine(input_path.poses[index].pose.position,
                                                 input_path.poses[i].pose.position,
                                                 input_path.poses[i + 1].pose.position);
        if (distance > threshold) {
            output_path.poses.push_back(input_path.poses[i]); // 若垂距大于阈值，则保留该点
            index = i; // 更新当前点的索引
        }
    }

    output_path.poses.push_back(input_path.poses[input_size - 1]); // 将最后一个点添加到输出路径中

    return output_path;
}

void doMsg(const nav_msgs::Path& input_path)
{
    path.publish(PerpendicularDistanceThreshold(input_path,1));
}

int main(int argc, char** argv)
{
  ros::init(argc, argv, "out_path"); //ROS initializes and sets the node name //ROS初始化 并设置节点名称 
  ros::NodeHandle nh;
  ros::Subscriber input_path = nh.subscribe<nav_msgs::Path>("/move_base/GlobalPlanner/plan", 10, doMsg);
  path = nh.advertise<nav_msgs::Path>("/output_path", 10, true);
  ros::spin();//循环读取接收的数据，并调用回调函数处理
  return 0;  
} 
