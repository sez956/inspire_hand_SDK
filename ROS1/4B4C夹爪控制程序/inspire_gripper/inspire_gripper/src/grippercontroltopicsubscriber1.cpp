#include <ros/ros.h>

#include <gripper_control.h>

#include <stdio.h>
#include <stdlib.h>
#include <vector>
#include <iostream>

#include <std_msgs/String.h>
#include "std_msgs/MultiArrayLayout.h"
#include "std_msgs/MultiArrayDimension.h"

#include "std_msgs/Int32MultiArray.h"

using namespace std;

int gripper_id_;
std::string port_name_;
int baudrate_;
int test_flags;
serial::Serial *com_port_;
uint8_t gripper_state_;
float setforce_;


int main(int argc, char *argv[])
{
    ros::init(argc, argv, "grippercontroltopicsubscriber1");
    ros::NodeHandle nh;

    //Read launch file params
    nh.getParam("inspire_gripper/gripper_id", gripper_id_);
    nh.getParam("inspire_gripper/portname", port_name_);
    nh.getParam("inspire_gripper/baudrate", baudrate_);
    nh.getParam("inspire_gripper/test_flags", test_flags);
    //Initialize and open serial port
    com_port_ = new serial::Serial(port_name_, (uint32_t)baudrate_, serial::Timeout::simpleTimeout(100));

    //topic

    ros::Publisher  pub = nh.advertise<std_msgs::Int32MultiArray>("chatter1", 1000);

    ros::Rate loop_rate(10);

    setforce_ = 200;

    while (ros::ok())
    {
        std_msgs::Int32MultiArray array;
        //Clear array
        array.data.clear();

        array.data.push_back(setforce_);

        //Publish array
        pub.publish(array);


        loop_rate.sleep();
    }

    return(EXIT_SUCCESS);
}
