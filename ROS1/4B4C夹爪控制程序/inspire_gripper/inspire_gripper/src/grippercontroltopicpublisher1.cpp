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

bool
set_2byte(serial::Serial *port, int add, int value)
{
    std::vector<uint8_t> output;
    // frame head
    output.push_back(0x55);
    output.push_back(0xAA);
    // length
    output.push_back(0x05);
    // ID
    output.push_back((uint8_t)gripper_id_);
    // command
    output.push_back(0x31); // write register
    // address
    output.push_back(add & 0xFF);
    output.push_back((add >> 8) & 0xFF);
    // data
    output.push_back(value & 0xFF);
    output.push_back((value >> 8) & 0xFF);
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
    if (test_flags == 1)
        ROS_INFO_STREAM("Write: " << s1);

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
    if (test_flags == 1)
        ROS_INFO_STREAM("Read: " << s2);

    if (input.size() > 0)
        return true;
    else
        return false;
}

void
setPOS1(serial::Serial *port, int pos)
{
    int add = 0x24;
    set_2byte(port, add, pos);
}

int Arr[12];

void arrayCallback1(const std_msgs::Int32MultiArray::ConstPtr& array)
{

    int i = 0;
    // print all the remaining numbers
    for(std::vector<int>::const_iterator it = array->data.begin(); it != array->data.end(); ++it)
    {

        Arr[i] = *it;
        printf("%d, ", Arr[i]);
        i++;
    }
    setPOS1(com_port_,Arr[0]);

    return;
}

int main(int argc, char *argv[])
{
    ros::init(argc, argv, "grippercontroltopicpublisher1");
    ros::NodeHandle nh;

    //topic
    ros::Subscriber sub = nh.subscribe("chatter1", 1000, arrayCallback1);

    ros::Rate loop_rate(10);

    //Read launch file params
    nh.getParam("inspire_gripper/gripper_id", gripper_id_);
    nh.getParam("inspire_gripper/portname", port_name_);
    nh.getParam("inspire_gripper/baudrate", baudrate_);
    nh.getParam("inspire_gripper/test_flags", test_flags);
    //Initialize and open serial port
    com_port_ = new serial::Serial(port_name_, (uint32_t)baudrate_, serial::Timeout::simpleTimeout(100));

    ros::spin();

    return(EXIT_SUCCESS);
}
