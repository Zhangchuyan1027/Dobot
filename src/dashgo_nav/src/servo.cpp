#include "ros/ros.h"
#include <iostream>
#include <string.h>
#include <string> 
#include <iostream>
#include <math.h>
#include <stdlib.h>    
#include <unistd.h>      
#include <sys/types.h>
#include <sys/stat.h>
#include <serial/serial.h>
#include <fcntl.h>          
#include <stdbool.h>
#include <tf/transform_broadcaster.h>
#include <std_msgs/String.h>
#include <std_msgs/Int32.h>
#include <std_msgs/Float32.h>
#include <dashgo_nav/servo.h>
#include <dashgo_nav/servoRequest.h>
#include <dashgo_nav/servoResponse.h>
#include <boost/bind.hpp>

using namespace std;

//Macro definition

typedef struct _RECEIVE_DATA_     
{
	    uint8_t rx[3];
	    uint8_t Flag_Stop;
		unsigned char Frame_Header;
		unsigned char Frame_Tail;
}RECEIVE_DATA;

//The robot chassis class uses constructors to initialize data, publish topics, etc
//机器人底盘类，使用构造函数初始化数据和发布话题等
class turn_on_robot
{
	public:
		turn_on_robot();  //Constructor //构造函数
		// ~turn_on_robot(); //Destructor //析构函数
		void Control();   //Loop control code //循环控制代码
		serial::Serial Stm32_Serial; //Declare a serial object //声明串口对象 

	private:
    
    ros::NodeHandle n;           //Create a ROS node handle //创建ROS节点句柄

    ros::Subscriber Servo_Sub; //Initialize the topic subscriber //初始化话题订阅者
  
    
    ros::ServiceServer  Servo_server;


    bool Get_Sensor_Data();   
    RECEIVE_DATA Receive_Data; //The serial port receives the data structure //串口接收数据结构体
       

    void Cmd_Vel_Callback(const std_msgs::Int32 &msg);  

    bool doReq(dashgo_nav::servo::Request& req,
          dashgo_nav::servo::Response& resp);

};



int main(int argc, char** argv)
{
  ros::init(argc, argv, "arm"); //ROS initializes and sets the node name //ROS初始化 并设置节点名称 
  turn_on_robot Robot_Control; //Instantiate an object //实例化一个对象
  Robot_Control.Control(); //Loop through data collection and publish the topic //循环执行数据采集和发布话题等操作
  return 0;  
} 

bool turn_on_robot::doReq(dashgo_nav::servo::Request& req,
          dashgo_nav::servo::Response& resp)
{
    char Send_Servo[2];

    Send_Servo[0] = 0xff;
    Send_Servo[1] = req.angle&0xff;

    try
    {
        Stm32_Serial.write((uint8_t *)Send_Servo,sizeof (Send_Servo)); //Sends data to the downloader via serial port //通过串口向下位机发送数据 
    }
    catch (serial::IOException& e)   
    {
        ROS_ERROR_STREAM("Unable to send data through serial port"); //If sending data fails, an error message is printed //如果发送数据失败，打印错误信息
    }

    return true;


}


// bool (dashgo_nav::servo::Request& req,dashgo_nav::servo::Response& resp)
// {
//     char Send_Servo[2];
//     Send_Servo[1] = 0xff;
//     Send_Servo[2] = req.angle&0xff;

//     try
//     {
//         Stm32_Serial.write((uint8_t *)Send_Servo,sizeof (Send_Servo)); //Sends data to the downloader via serial port //通过串口向下位机发送数据 
//     }
//     catch (serial::IOException& e)   
//     {
//         ROS_ERROR_STREAM("Unable to send data through serial port"); //If sending data fails, an error message is printed //如果发送数据失败，打印错误信息
//     }

//     return true;
// }   

void turn_on_robot::Cmd_Vel_Callback(const std_msgs::Int32 &msg)
{
    char Send_Servo[2];

    Send_Servo[0] = 0xff;
    Send_Servo[1] = msg.data&0xff;

    try
    {
        Stm32_Serial.write((uint8_t *)Send_Servo,sizeof (Send_Servo)); //Sends data to the downloader via serial port //通过串口向下位机发送数据 
    }
    catch (serial::IOException& e)   
    {
        ROS_ERROR_STREAM("Unable to send data through serial port"); //If sending data fails, an error message is printed //如果发送数据失败，打印错误信息
    }

}

bool turn_on_robot::Get_Sensor_Data()
{
  short transition_16=0; //Intermediate variable //中间变量
  uint8_t i=0,check=0, error=1,Receive_Data_Pr[1]; //Temporary variable to save the data of the lower machine //临时变量，保存下位机数据
  static int count; //Static variable for counting //静态变量，用于计数
  Stm32_Serial.read(Receive_Data_Pr,sizeof(Receive_Data_Pr)); //Read the data sent by the lower computer through the serial port //通过串口读取下位机发送过来的数据
  
  Receive_Data.rx[count] = Receive_Data_Pr[0]; //Fill the array with serial data //串口数据填入数组

  Receive_Data.Frame_Header = Receive_Data.rx[0]; //The first part of the data is the frame header 0X7B //数据的第一位是帧头0X7B
  ROS_INFO("%x-%x-%x",Receive_Data.rx[0],Receive_Data.rx[1],Receive_Data.rx[2]);
  if(Receive_Data_Pr[0] == 0x78 || count>0) //Ensure that the first data in the array is FRAME_HEADER //确保数组第一个数据为FRAME_HEADER
    {
    count++;
    ROS_INFO("ok1");
    }
  else 
  	count=0;
  if(count == 3) //Verify the length of the packet //验证数据包的长度

  {

  }

}

void turn_on_robot::Control()
{
    Get_Sensor_Data();
    ros::spin();   //The loop waits for the callback function //循环等待回调函数
}

turn_on_robot::turn_on_robot()
{

  ros::NodeHandle private_nh("~"); //Create a node handle //创建节点句柄

  ROS_INFO_STREAM("Data ready"); //Prompt message //提示信息

  try
  { 
    //Attempts to initialize and open the serial port //尝试初始化与开启串口
    Stm32_Serial.setPort("/dev/arm"); //Select the serial port number to enable //选择要开启的串口号
    Stm32_Serial.setBaudrate(115200); //Set the baud rate //设置波特率
    serial::Timeout _time = serial::Timeout::simpleTimeout(2000); //Timeout //超时等待
    Stm32_Serial.setTimeout(_time);
    Stm32_Serial.open(); //Open the serial port //开启串口
  }
  catch (serial::IOException& e)
  {
    ROS_ERROR_STREAM("wheeltec_robot can not open serial port,Please check the serial port cable! "); //If opening the serial port fails, an error message is printed //如果开启串口失败，打印错误信息
  }
  if(Stm32_Serial.isOpen())
  {
    ROS_INFO_STREAM("wheeltec_robot serial port opened"); //Serial port opened successfully //串口开启成功提示
  }

  Servo_Sub  = n.subscribe("servo_angle",1, &turn_on_robot::Cmd_Vel_Callback, this); 
  Servo_server = n.advertiseService("ServoAngle", &turn_on_robot::doReq, this);

  char Send_tx[2] = {0xff,0x30};

  try
  {

    Stm32_Serial.write((uint8_t *)Send_tx,sizeof (Send_tx)); //Sends data to the downloader via serial port //通过串口向下位机发送数据 

  }
  catch (serial::IOException& e)   
  {
    ROS_ERROR_STREAM("Unable to send data through serial port"); //If sending data fails, an error message is printed //如果发送数据失败，打印错误信息
  }

}