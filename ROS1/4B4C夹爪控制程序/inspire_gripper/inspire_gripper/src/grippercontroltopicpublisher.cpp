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
int test_flags_;
int Serial_flags_;
serial::Serial *com_port_;
int gripper_state_;
float curpos_;
float curforce_;

int
get_2byte(serial::Serial *port, int add)
{
    std::vector<uint8_t> output;
    // frame head
    output.push_back(0x55);
    output.push_back(0xAA);
    // length
    output.push_back(0x04);
    // ID
    output.push_back((uint8_t)gripper_id_);
    // command
    output.push_back(0x32); // read register
    // address
    output.push_back(add & 0xFF);
    output.push_back((add >> 8) & 0xFF);
    // data
    output.push_back(0x01);
    // checknum
    uint8_t check_num = 0;
    for(int byte = 2; byte <= output[2] + 3; byte++)
    {
        check_num += output[byte];
    }
    output.push_back(check_num);
    
    //Send message to the module
    port->write(output);

    ros::Duration(0.015).sleep();

    std::string s1;
    for (int i = 0; i < output.size(); ++i)
    {
        char str[16];
        sprintf(str, "%02X", output[i]);
        s1 = s1 + str + " ";
    }
    if (test_flags_ == 1)
        ROS_INFO_STREAM("Write: " << s1);

    //Read response
    std::vector<uint8_t> input;
    while (input.empty())
    {
        port->read(input, (size_t)64);
    }

    std::string s2;
    for (int i = 0; i < input.size(); ++i)
    {
        char str[16];
        sprintf(str, "%02X", input[i]);
        s2 = s2 + str + " ";
    }
    if (test_flags_ == 1)
        ROS_INFO_STREAM("Read: " << s2);

    int returnval = input[7] + (input[8] << 8);
    
    return returnval;
}

void
getPOS_ACT1(serial::Serial *port)
{
    int add = 0x26;
    float value = get_2byte(port, add)/16384.0*10;

    curpos_= value;
}

void
getFORCE_ACT1(serial::Serial *port)
{
    int add = 0x29;
    float value = get_2byte(port, add)/16384.0*200;

    curforce_ = value;
}

int main(int argc, char *argv[])
{
    ros::init(argc, argv, "grippercontroltopicpublisher");
    ros::NodeHandle nh;

    //topic
    ros::Publisher chatter_pub = nh.advertise<std_msgs::Int32MultiArray>("chatter", 1000);

    ros::Rate loop_rate(10);

    //Read launch file params
    nh.getParam("inspire_gripper/gripper_id", gripper_id_);
    nh.getParam("inspire_gripper/portname", port_name_);
    nh.getParam("inspire_gripper/baudrate", baudrate_);
    nh.getParam("inspire_gripper/test_flags", test_flags_);
    
    //Initialize and open serial port
    com_port_ = new serial::Serial(port_name_, (uint32_t)baudrate_, serial::Timeout::simpleTimeout(100));

    while (ros::ok())
    {
        //get the param Serial_flags
        nh.getParam("inspire_gripper/Serial_flags", Serial_flags_);
        if(Serial_flags_ == 0)
        {
            ROS_INFO_STREAM("close the Serial");
        }
        else if (Serial_flags_ == 1)
        {
            std_msgs::Int32MultiArray array;

            //Clear array
            array.data.clear();
            getPOS_ACT1(com_port_);
            getFORCE_ACT1(com_port_);

            array.data.push_back(curpos_);
            array.data.push_back(curforce_);

            //Publish array
            chatter_pub.publish(array);
            loop_rate.sleep();
        }
    }

    return (EXIT_SUCCESS);
}
