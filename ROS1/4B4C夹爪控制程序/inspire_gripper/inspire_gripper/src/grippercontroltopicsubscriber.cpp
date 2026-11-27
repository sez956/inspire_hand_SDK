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
float setpos_;
float setforce_;

int Arr[12];

void arrayCallback(const std_msgs::Int32MultiArray::ConstPtr &array)
{

    int i = 0;
    // print all the remaining numbers
    for (std::vector<int>::const_iterator it = array->data.begin(); it != array->data.end(); ++it)
    {
        if (i == 0)
            printf("act_pos:");
        if (i == 1)
            printf("\nact_force:");

        Arr[i] = *it;
        printf("%d, ", Arr[i]);
        if (i == 1)
            printf("\n\n");
        i++;
    }

    return;
}
int main(int argc, char *argv[])
{
    ros::init(argc, argv, "grippercontroltopicsubscriber");
    ros::NodeHandle nh;

    //Read launch file params
    nh.getParam("inspire_gripper/gripper_id", gripper_id_);
    nh.getParam("inspire_gripper/portname", port_name_);
    nh.getParam("inspire_gripper/baudrate", baudrate_);
    nh.getParam("inspire_gripper/test_flags", test_flags);

    //topic
    ros::Subscriber sub = nh.subscribe("chatter", 1000, arrayCallback);
    ros::spin();

    return (EXIT_SUCCESS);
}
